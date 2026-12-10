/*
 * Copyright (c) 2014-2024 Key4hep-Project.
 *
 * This file is part of Key4hep.
 * See https://key4hep.github.io/key4hep-doc/ for further info.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

// k4ActsTracking
#include "k4ActsTracking/CKFRunner.hxx"
#include "k4ActsTracking/CellIDSelector.h"
#include "k4ActsTracking/Helpers.hxx"
#include "k4ActsTracking/IActsGeoSvc.h"
#include "k4ActsTracking/Measurement.hxx"
#include "k4ActsTracking/SourceLink.hxx"

// k4FWCore
#include <k4FWCore/GaudiChecks.h>
#include <k4FWCore/Transformer.h>

#include <podio/ObjectID.h>
// edm4hep
#include <edm4hep/TrackCollection.h>
#include <edm4hep/TrackerHitPlaneCollection.h>
#include <edm4hep/TrackerHitSimTrackerHitLinkCollection.h>

// Gaudi
#include <Gaudi/Property.h>
#include <GaudiKernel/SmartIF.h>

// DD4hep
#include <DDSegmentation/BitFieldCoder.h>

// ACTS
#include <Acts/Definitions/Units.hpp>
#include <Acts/EventData/BoundTrackParameters.hpp>
#include <Acts/EventData/FreeTrackParameters.hpp>
#include <Acts/EventData/ParticleHypothesis.hpp>
#include <Acts/EventData/SeedContainer.hpp>
#include <Acts/EventData/SpacePointContainer.hpp>
#include <Acts/Geometry/GeometryContext.hpp>
#include <Acts/MagneticField/MagneticFieldContext.hpp>
#include <Acts/MagneticField/MagneticFieldProvider.hpp>
#include <Acts/Seeding/BroadTripletSeedFilter.hpp>
#include <Acts/Seeding/CylindricalSpacePointGrid.hpp>
#include <Acts/Seeding/DoubletSeedFinder.hpp>
#include <Acts/Seeding/EstimateTrackParamsFromSeed.hpp>
#include <Acts/Seeding/TripletSeedFinder.hpp>
#include <Acts/Seeding/TripletSeeder.hpp>
#include <Acts/Surfaces/PlaneSurface.hpp>
#include <Acts/Utilities/Logger.hpp>
#include <Acts/Utilities/RangeXD.hpp>
#include <Acts/Utilities/VectorHelpers.hpp>

// TBB
#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>
#include <tbb/partitioner.h>
#include <tbb/task_arena.h>

#include <fmt/ostream.h>

// Standard
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <vector>

using namespace Acts::UnitLiterals;

template <>
struct fmt::formatter<podio::ObjectID> : fmt::ostream_formatter {};

namespace {
/// Build straight-line bound track parameters for a telescope seed.
///
/// In a field-free tracker (the ACTS constant field is 0 for a telescope like
/// LUXE) the trajectory through the planar layers is a straight line, so the
/// conformal/helix estimate used by the cylindrical seeder does not apply.
/// The seed direction is taken from the bottom->top space points; the momentum
/// magnitude is not measurable without curvature, so a nominal value is used
/// (it does not affect the straight-line propagation, only the covariance
/// scale and the reported q/p). The parameters are expressed at the start SP:
/// the bottom one, or the top one with @p propagateBackward (outside-in), whose
/// surface @p startSurface is and whose hit @p startHit gives the time (shifted
/// for @p betaHypothesis, see ACTSTracking::hitTime).
std::optional<Acts::BoundTrackParameters> estimateStraightLineSeedParameters(
    const Acts::GeometryContext& geoCtx, const Acts::Surface& startSurface, const Acts::Vector3& bottomPos,
    const Acts::Vector3& topPos, const edm4hep::TrackerHit& startHit, double nominalP, double errPos, double errPhi,
    double errLambda, double errRelP, double errTime, double errQOverP, bool propagateBackward, double betaHypothesis) {
  const Acts::Vector3 dir = (topPos - bottomPos).normalized();
  const Acts::Vector3& startPos = propagateBackward ? topPos : bottomPos;

  // The start position is derived from the surface, so it lies on it; use a
  // generous tolerance to guard against round-off in the global<->local map.
  Acts::Result<Acts::Vector2> local = startSurface.globalToLocal(geoCtx, startPos, dir, 1 * Acts::UnitConstants::mm);
  if (!local.ok()) {
    return std::nullopt;
  }

  Acts::BoundVector params = Acts::BoundVector::Zero();
  params[Acts::eBoundLoc0] = (*local)[0];
  params[Acts::eBoundLoc1] = (*local)[1];
  params[Acts::eBoundDir0] = Acts::VectorHelpers::phi(dir);
  params[Acts::eBoundDir1] = Acts::VectorHelpers::theta(dir);
  params[Acts::eBoundQOverP] = 1.0 / nominalP; // charge sign is irrelevant at B = 0
  params[Acts::eBoundTime] = ACTSTracking::hitTime(startHit, betaHypothesis);

  Acts::BoundMatrix cov =
      ACTSTracking::makeInitialCovariance(nominalP, errPos, errPhi, errLambda, errRelP, errTime, errQOverP);
  return Acts::BoundTrackParameters(startSurface.getSharedPtr(), params, cov, Acts::ParticleHypothesis::pion());
}

/// True if @p pred holds for an element of @p sorted (ordered in phi) with phi
/// in [lo, hi]. The range may extend beyond +-pi, in which case it wraps around.
template <class T, class Pred>
bool anyInPhiRange(const std::vector<T>& sorted, double lo, double hi, Pred pred) {
  constexpr double pi = std::numbers::pi;
  auto scan = [&](double from, double to) {
    for (auto it = std::ranges::lower_bound(sorted, static_cast<float>(from), {}, &T::phi);
         it != sorted.end() && it->phi <= to; ++it) {
      if (pred(*it)) {
        return true;
      }
    }
    return false;
  };
  return scan(std::max(lo, -pi), std::min(hi, pi)) || (lo < -pi && scan(lo + 2 * pi, pi)) ||
         (hi > pi && scan(-pi, hi - 2 * pi));
}
} // namespace

/**
 * @brief Seeded CKF tracking algorithm using ActsGeoSvc.
 *
 * Obtains the tracking geometry, magnetic field and surface–cellID mapping
 * directly from IActsGeoSvc.
 *
 * ACTS contexts (geometry, magnetic-field, calibration) are default-
 * constructed as documented by the ACTS framework.
 */
struct CKFTrackingAlg final
    : k4FWCore::MultiTransformer<std::tuple<edm4hep::TrackCollection, edm4hep::TrackCollection>(
          const edm4hep::TrackerHitPlaneCollection&, const edm4hep::TrackerHitSimTrackerHitLinkCollection&)> {
  CKFTrackingAlg(const std::string& name, ISvcLocator* svcLoc);

  StatusCode initialize() override;

  StatusCode finalize() override;

  std::tuple<edm4hep::TrackCollection, edm4hep::TrackCollection>
  operator()(const edm4hep::TrackerHitPlaneCollection& trackerHitCollection,
             const edm4hep::TrackerHitSimTrackerHitLinkCollection& trackerHitRelations) const override;

  // ----- private helpers ---------------------------------------------------
private:
  /// Minimal per-hit information needed to build the seeding space points. The
  /// global position and rho/z variances are computed during the hit loop; the
  /// cylindrical seeder additionally uses r/phi/varR/varZ, while the telescope
  /// seeder only needs the global position and source link.
  struct SeedInput {
    float x, y, z, r, phi;
    float varR, varZ;
    float t, varT;
    ACTSTracking::SourceLink sourceLink;
    float sigma = 0.f;         ///< position resolution (largest local direction)
    int miniDoubletLayer = -1; ///< index into MiniDoublet_Layers, -1 if not required
  };

  /// Hit on a partner sensor of a mini-doublet layer.
  struct MiniDoubletPartner {
    float r, phi, z, sigma;
  };

  /// Remove the seeding space points on mini-doublet layers that have no
  /// compatible hit on the partner sensor (see MiniDoublet_Layers).
  void filterMiniDoublets(std::vector<SeedInput>& seedInputs, std::vector<std::vector<MiniDoubletPartner>>& partners,
                          float bFieldInZ) const;

  /// Convert the seeds found by the triplet seeder into ACTS bound track
  /// parameters. The space point indices stored in @p seeds reference
  /// @p spacePoints. The measurement indices and the edm4hep seed track (state
  /// + hits, written after the CKF so deduplicated seeds can be left out) of
  /// each converted seed go to @p seedMeasurements and @p seedTracks, parallel
  /// to the returned parameters.
  std::vector<Acts::BoundTrackParameters>
  seedsToParameters(const Acts::SeedContainer& seeds, const Acts::SpacePointContainer& spacePoints,
                    const ACTSTracking::HitContainer& hits, Acts::MagneticFieldProvider::Cache& magCache,
                    std::vector<ACTSTracking::SeedMeasurements>& seedMeasurements,
                    std::vector<ACTSTracking::PendingSeedTrack>& seedTracks) const;

  /// Straight-line telescope seeding for field-free planar geometries (e.g.
  /// LUXE). Groups the seed-selected space points into layers along z, forms
  /// collinear triplets, builds straight-line seed parameters + edm4hep seed
  /// tracks and, when RunCKF is set, runs the CKF over them. Only used when
  /// SeedingMode == "Telescope"; the cylindrical clients never reach it.
  void runTelescopeSeeding(const std::vector<SeedInput>& seedInputs,
                           const ACTSTracking::MeasurementContainer& measurements,
                           const ACTSTracking::SourceLinkContainer& sourceLinks, const ACTSTracking::HitContainer& hits,
                           edm4hep::TrackCollection& seedCollection, edm4hep::TrackCollection& trackCollection,
                           Acts::MagneticFieldProvider::Cache& magCache) const;

  // ----- Gaudi properties --------------------------------------------------

  /// @name Run control
  ///@{
  Gaudi::Property<bool> m_runCKF{this, "RunCKF", true, "Run tracking using CKF. False means stop at seeding."};
  Gaudi::Property<bool> m_doTwoWayCKF{this, "DoTwoWayCKF", false,
                                      "Run two-way CKF: first pass + smooth + second pass in opposite direction."};
  Gaudi::Property<bool> m_inflateCovarianceTwoWay{this, "InflateCovarianceTwoWay", true,
                                                  "Inflate covariance before the second CKF pass."};
  Gaudi::Property<double> m_twoWayInflateCovarianceFactor{this, "TwoWayInflateCovarianceFactor", 100.0,
                                                          "Covariance inflation factor for the second CKF pass."};
  Gaudi::Property<bool> m_propagateBackward{
      this, "PropagateBackward", false,
      "Find tracks outside-in: start the CKF at the outermost seed SP and propagate backward through the other seed "
      "SPs toward the beamline."};
  Gaudi::Property<bool> m_extrapolateToCalo{
      this, "ExtrapolateToCalo", true,
      "Extrapolate fitted tracks to the calorimeter face and add an AtCalorimeter track state."};
  Gaudi::Property<bool> m_addEndcapCaloState{
      this, "AddEndcapCaloState", false,
      "Give a track that crosses both calorimeter sections one AtCalorimeter track state per section instead of a "
      "single one. A track entering the barrel face close to the barrel/endcap corner goes on to enter the endcap "
      "too; with this enabled it gets a second AtCalorimeter state there, appended after the barrel one (the states "
      "are ordered as the track crosses them). Off by default, since a consumer looking up 'the' AtCalorimeter state "
      "by location would silently see only the barrel one. Ignored unless ExtrapolateToCalo is set."};
  ///@}

  /// @name Seeding mode
  ///@{
  /// Selects the seeding strategy. "Cylindrical" (default) is the collider/
  /// barrel triplet helix seeder and is used by all existing clients. "Telescope"
  /// switches to the straight-line, layer-based seeder for field-free planar
  /// geometries (e.g. LUXE); it does not touch the cylindrical code path.
  Gaudi::Property<std::string> m_seedingMode{this, "SeedingMode", "Cylindrical",
                                             "Seeding strategy: \"Cylindrical\" (default) or \"Telescope\"."};
  ///@}

  /// @name Telescope seeding configuration (only used when SeedingMode == "Telescope")
  ///@{
  Gaudi::Property<float> m_telescope_layerZTolerance{
      this, "Telescope_LayerZTolerance", 20.0,
      "Maximum |dz| [mm] between space points assigned to the same telescope layer."};
  Gaudi::Property<float> m_telescope_collinearityCut{
      this, "Telescope_CollinearityCut", 2.0,
      "Maximum transverse distance [mm] of the middle space point from the bottom-top line for a triplet seed."};
  Gaudi::Property<float> m_telescope_nominalMomentum{
      this, "Telescope_NominalMomentum", 5.0,
      "Nominal seed momentum [GeV] used for the straight-line (field-free) seed parameters."};
  Gaudi::Property<float> m_telescope_referenceZ{
      this, "Telescope_ReferenceZ", 0.0,
      "z [mm] of the beam-perpendicular reference plane the fitted tracks are extrapolated to for the AtIP track "
      "state. Replaces the beamline perigee, which is unreachable for beam-parallel telescope tracks."};
  ///@}

  /// @name Seed-finding configuration
  ///@{
  Gaudi::Property<float> m_seedFinding_rMax{this, "SeedFinding_RMax", 150, "Maximum radius of hits to consider."};
  Gaudi::Property<float> m_seedFinding_deltaRMin{this, "SeedFinding_DeltaRMin", 5,
                                                 "Minimum dR between hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaRMax{this, "SeedFinding_DeltaRMax", 80,
                                                 "Maximum dR between hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaRMinTop{this, "SeedFinding_DeltaRMinTop", 0.f,
                                                    "Minimum dR between reference and outer hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaRMaxTop{this, "SeedFinding_DeltaRMaxTop", 0.f,
                                                    "Maximum dR between reference and outer hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaRMinBottom{this, "SeedFinding_DeltaRMinBottom", 0.f,
                                                       "Minimum dR between reference and inner hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaRMaxBottom{this, "SeedFinding_DeltaRMaxBottom", 0.f,
                                                       "Maximum dR between reference and inner hits in a seed."};
  Gaudi::Property<float> m_seedFinding_deltaZMax{
      this, "SeedFinding_DeltaZMax", 0.f,
      "Maximum |dz| between the hits of a seed doublet [mm] (ACTS DoubletSeedFinder deltaZMin/Max = -/+ this); "
      "<= 0 disables the cut."};
  Gaudi::Property<float> m_seedFinding_collisionRegion{this, "SeedFinding_CollisionRegion", 75.0,
                                                       "Half-size of the collision region along z."};
  Gaudi::Property<float> m_seedFinding_zMax{this, "SeedFinding_ZMax", 600.0, "Maximum |z| of hits to consider."};
  Gaudi::Property<float> m_seedFinding_sigmaScattering{this, "SeedFinding_SigmaScattering", 50.0,
                                                       "Number of sigmas allowed in scattering angle."};
  Gaudi::Property<float> m_seedFinding_radLengthPerSeed{this, "SeedFinding_RadLengthPerSeed", 0.1,
                                                        "Average radiation length per seed."};
  Gaudi::Property<float> m_seedFinding_spacePointVarianceScale{
      this, "SeedFinding_SpacePointVarianceScale", 1.0,
      "Factor applied to the seeding space point variances (rho, z), k^2 for a k sigma slope compatibility."};
  Gaudi::Property<float> m_seedFinding_minPt{this, "SeedFinding_MinPt", 500.0, "Minimum pT of tracks to seed [MeV]."};
  Gaudi::Property<float> m_seedFinding_impactMax{this, "SeedFinding_ImpactMax", 3.0,
                                                 "Maximum d0 of tracks to seed [mm]."};
  Gaudi::Property<std::map<std::string, double>> m_hitTimeResolutions{
      this,
      "HitTimeResolutions",
      {},
      "Fallback per-sensor time resolutions in ns, keyed by CellIDSelector selection string, for hits without a "
      "time error (e.g. digitized before EDM4hep 1.2). The selections must not overlap."};
  Gaudi::Property<float> m_seedFinding_doubletTimeCutNSigma{
      this, "SeedFinding_DoubletTimeCutNSigma", -1.0f,
      "Max TOF-corrected time difference between doublet space points, in units of their combined time "
      "resolution (ACTS DoubletSeedFinder useTime); <= 0 disables the time cut."};
  Gaudi::Property<float> m_seedFinding_tripletTimeChi2Max{
      this, "SeedFinding_TripletTimeChi2Max", -1.0f,
      "Max chi2 of the three TOF-corrected triplet times around their weighted mean (ACTS TripletSeedFinder "
      "useTime); <= 0 disables the time cut."};
  Gaudi::Property<bool> m_seedFinding_interactionPointCut{this, "SeedFinding_InteractionPointCut", false,
                                                          "Apply the interaction-point compatibility cut in seeding."};
  Gaudi::Property<bool> m_useHitTimeInCKF{
      this, "UseHitTimeInCKF", false,
      "If true, include hit time as a 3rd CKF measurement dimension (eBoundTime). Hit times must not be "
      "corrected for the time of flight (DDPlanarDigi CorrectTimesForPropagation=False)."};
  Gaudi::Property<double> m_timeBetaHypothesis{
      this, "TimeBetaHypothesis", 1.0,
      "Velocity (beta=v/c) assumed for the hit times in the seeding time cuts, the seed time and the "
      "CKF time measurement: each hit time is shifted by -|x| (1/beta - 1) / c, so a particle of this beta from "
      "the origin looks like beta = 1. Track-state times are then in the shifted frame. 1 = no shift."};

  std::vector<std::string> m_default_empty_vec;
  Gaudi::Property<std::vector<std::string>> m_seedFinding_zBinEdges{this, "SeedFinding_zBinEdges", m_default_empty_vec,
                                                                    "Custom z bin edges for the seeding grid."};
  Gaudi::Property<int> m_zTopBinLen{this, "SeedFinding_zTopBinLen", 1, "Number of top bins along Z for seeding."};
  Gaudi::Property<int> m_zBottomBinLen{this, "SeedFinding_zBottomBinLen", 1,
                                       "Number of bottom bins along Z for seeding."};
  Gaudi::Property<int> m_phiTopBinLen{this, "SeedFinding_phiTopBinLen", 1, "Number of top bins along phi for seeding."};
  Gaudi::Property<int> m_phiBottomBinLen{this, "SeedFinding_phiBottomBinLen", 1,
                                         "Number of bottom bins along phi for seeding."};

  Gaudi::Property<float> m_seedFinding_deltaRMiddleMinSPRange{
      this, "SeedFinding_DeltaRMiddleMinSPRange", 10 * Acts::UnitConstants::mm,
      "Lower offset added to the rounded minimum radius when computing the variable middle space-point range."};
  Gaudi::Property<float> m_seedFinding_deltaRMiddleMaxSPRange{
      this, "SeedFinding_DeltaRMiddleMaxSPRange", 10 * Acts::UnitConstants::mm,
      "Upper offset subtracted from the rounded maximum radius when computing the variable middle space-point range."};
  ///@}

  /// @name Seed filter configuration
  ///@{
  Gaudi::Property<float> m_seedFilter_deltaInvHelixDiameter{
      this, "SeedFilter_DeltaInvHelixDiameter", 0.00003 * (1 / Acts::UnitConstants::mm),
      "Allowed difference in curvature (inverted seed radii) between two compatible seeds."};
  Gaudi::Property<float> m_seedFilter_compatSeedWeight{
      this, "SeedFilter_CompatSeedWeight", 200, "Weight added to a seed when a compatible seed is found (c1 factor)."};
  Gaudi::Property<float> m_seedFilter_impactWeightFactor{
      this, "SeedFilter_ImpactWeightFactor", 1,
      "Factor multiplying the transverse impact parameter d0, subtracted from the seed weight (c2 factor)."};
  Gaudi::Property<float> m_seedFilter_zOriginWeightFactor{
      this, "SeedFilter_ZOriginWeightFactor", 1,
      "Factor multiplying the longitudinal impact parameter z0, subtracted from the seed weight (c3 factor)."};
  Gaudi::Property<unsigned int> m_seedFilter_maxSeedsPerSpM{
      this, "SeedFilter_MaxSeedsPerSpM", 1, "Maximum number (minus one) of accepted seeds per middle space-point."};
  Gaudi::Property<unsigned int> m_seedFilter_compatSeedLimit{
      this, "SeedFilter_CompatSeedLimit", 2,
      "Maximum number of compatible space-points used in the score calculation."};
  Gaudi::Property<float> m_seedFilter_seedWeightIncrement{
      this, "SeedFilter_SeedWeightIncrement", 0,
      "Weight increment applied when the number of compatible seeds exceeds NumSeedIncrement."};
  Gaudi::Property<float> m_seedFilter_numSeedIncrement{
      this, "SeedFilter_NumSeedIncrement", std::numeric_limits<float>::max(),
      "Number of compatible seeds above which SeedWeightIncrement is applied (default: effectively disabled)."};
  Gaudi::Property<float> m_seedFilter_absDeltaEtaWeightFactor{
      this, "SeedFilter_AbsDeltaEtaWeightFactor", 0,
      "Weight factor for the abs(delta-eta) penalty between seed direction and beamspot-to-pca vector (0 disables)."};
  Gaudi::Property<float> m_seedFilter_absDeltaEtaMinImpact{
      this, "SeedFilter_AbsDeltaEtaMinImpact", 2 * Acts::UnitConstants::mm,
      "Minimum impact parameter required to apply the abs(delta-eta) weight."};
  Gaudi::Property<bool> m_seedFilter_seedConfirmation{
      this, "SeedFilter_SeedConfirmation", false,
      "Enable quality seed confirmation, defined per (r, z) detector region by the seed confirmation ranges."};
  Gaudi::Property<unsigned int> m_seedFilter_maxSeedsPerSpMConf{
      this, "SeedFilter_MaxSeedsPerSpMConf", 5,
      "Maximum number of normal-quality seeds per middle space-point in seed confirmation."};
  Gaudi::Property<unsigned int> m_seedFilter_maxQualitySeedsPerSpMConf{
      this, "SeedFilter_MaxQualitySeedsPerSpMConf", 5,
      "Maximum number of high-quality seeds per inner-middle space-point doublet in seed confirmation."};
  Gaudi::Property<bool> m_seedFilter_useDeltaRinsteadOfTopRadius{
      this, "SeedFilter_UseDeltaRinsteadOfTopRadius", false,
      "Use deltaR between top and middle space-point instead of the top radius to search for compatible SPs."};
  ///@}

  /// @name Seed confirmation ranges (only used when SeedFilter_SeedConfirmation is true)
  ///@{
  Gaudi::Property<float> m_centralSeedConf_zMin{
      this, "SeedFilter_CentralSeedConf_ZMin", std::numeric_limits<float>::lowest(),
      "Central region: minimum z of the middle space-point splitting the seed confirmation region."};
  Gaudi::Property<float> m_centralSeedConf_zMax{
      this, "SeedFilter_CentralSeedConf_ZMax", std::numeric_limits<float>::max(),
      "Central region: maximum z of the middle space-point splitting the seed confirmation region."};
  Gaudi::Property<float> m_centralSeedConf_rMax{
      this, "SeedFilter_CentralSeedConf_RMax", std::numeric_limits<float>::max(),
      "Central region: inner space-point radius splitting the seed confirmation region."};
  Gaudi::Property<unsigned int> m_centralSeedConf_nTopForLargeR{
      this, "SeedFilter_CentralSeedConf_NTopForLargeR", 0,
      "Central region: minimum compatible outer SPs required if the inner SP radius is larger than RMax."};
  Gaudi::Property<unsigned int> m_centralSeedConf_nTopForSmallR{
      this, "SeedFilter_CentralSeedConf_NTopForSmallR", 0,
      "Central region: minimum compatible outer SPs required if the inner SP radius is smaller than RMax."};
  Gaudi::Property<float> m_centralSeedConf_minBottomRadius{
      this, "SeedFilter_CentralSeedConf_MinBottomRadius", 60 * Acts::UnitConstants::mm,
      "Central region: minimum radius for the inner seed component in quality seed confirmation."};
  Gaudi::Property<float> m_centralSeedConf_maxZOrigin{
      this, "SeedFilter_CentralSeedConf_MaxZOrigin", 150 * Acts::UnitConstants::mm,
      "Central region: maximum longitudinal impact parameter of the seed in quality seed confirmation."};
  Gaudi::Property<float> m_centralSeedConf_minImpact{
      this, "SeedFilter_CentralSeedConf_MinImpact", 1 * Acts::UnitConstants::mm,
      "Central region: minimum impact parameter of the seed in quality seed confirmation."};

  Gaudi::Property<float> m_forwardSeedConf_zMin{
      this, "SeedFilter_ForwardSeedConf_ZMin", std::numeric_limits<float>::lowest(),
      "Forward region: minimum z of the middle space-point splitting the seed confirmation region."};
  Gaudi::Property<float> m_forwardSeedConf_zMax{
      this, "SeedFilter_ForwardSeedConf_ZMax", std::numeric_limits<float>::max(),
      "Forward region: maximum z of the middle space-point splitting the seed confirmation region."};
  Gaudi::Property<float> m_forwardSeedConf_rMax{
      this, "SeedFilter_ForwardSeedConf_RMax", std::numeric_limits<float>::max(),
      "Forward region: inner space-point radius splitting the seed confirmation region."};
  Gaudi::Property<unsigned int> m_forwardSeedConf_nTopForLargeR{
      this, "SeedFilter_ForwardSeedConf_NTopForLargeR", 0,
      "Forward region: minimum compatible outer SPs required if the inner SP radius is larger than RMax."};
  Gaudi::Property<unsigned int> m_forwardSeedConf_nTopForSmallR{
      this, "SeedFilter_ForwardSeedConf_NTopForSmallR", 0,
      "Forward region: minimum compatible outer SPs required if the inner SP radius is smaller than RMax."};
  Gaudi::Property<float> m_forwardSeedConf_minBottomRadius{
      this, "SeedFilter_ForwardSeedConf_MinBottomRadius", 60 * Acts::UnitConstants::mm,
      "Forward region: minimum radius for the inner seed component in quality seed confirmation."};
  Gaudi::Property<float> m_forwardSeedConf_maxZOrigin{
      this, "SeedFilter_ForwardSeedConf_MaxZOrigin", 150 * Acts::UnitConstants::mm,
      "Forward region: maximum longitudinal impact parameter of the seed in quality seed confirmation."};
  Gaudi::Property<float> m_forwardSeedConf_minImpact{
      this, "SeedFilter_ForwardSeedConf_MinImpact", 1 * Acts::UnitConstants::mm,
      "Forward region: minimum impact parameter of the seed in quality seed confirmation."};
  ///@}

  /// @name Track-fit initial error estimates
  ///@{
  Gaudi::Property<double> m_initialTrackError_pos{this, "InitialTrackError_Pos", 10 * Acts::UnitConstants::um,
                                                  "Initial track error for local position."};
  Gaudi::Property<double> m_initialTrackError_phi{this, "InitialTrackError_Phi", 1 * Acts::UnitConstants::degree,
                                                  "Initial track error for phi."};
  Gaudi::Property<double> m_initialTrackError_relP{this, "InitialTrackError_RelP", 0.25,
                                                   "Initial track error for momentum (relative)."};
  Gaudi::Property<double> m_initialTrackError_qOverP{
      this, "InitialTrackError_QOverP", 0 / Acts::UnitConstants::GeV,
      "Initial track error for q/p (absolute), added in quadrature to the relative one."};
  Gaudi::Property<double> m_initialTrackError_lambda{this, "InitialTrackError_Lambda", 1 * Acts::UnitConstants::degree,
                                                     "Initial track error for lambda."};
  Gaudi::Property<double> m_initialTrackError_time{this, "InitialTrackError_Time", 100 * Acts::UnitConstants::ns,
                                                   "Initial track error for time."};
  Gaudi::Property<double> m_CKF_chi2CutOff{this, "CKF_Chi2CutOff", 15, "Maximum local chi2 contribution."};
  Gaudi::Property<int32_t> m_CKF_numMeasurementsCutOff{this, "CKF_NumMeasurementsCutOff", 10,
                                                       "Maximum measurements on a single surface."};
  Gaudi::Property<double> m_CKF_chi2CutOffOutlier{
      this, "CKF_Chi2CutOffOutlier", std::numeric_limits<double>::max(),
      "Maximum local chi2 for a failing hit to be kept as an outlier; above this it becomes a hole."};
  Gaudi::Property<unsigned int> m_maxPropagationSteps{
      this, "MaxPropagationSteps", ACTSTracking::kDefaultMaxPropagationSteps,
      "Maximum number of propagation steps for CKF track finding, IP/reference-surface extrapolation and "
      "calorimeter-face extrapolation."};

  /// @name CKF branch stopper (early termination of candidate branches)
  ///@{
  Gaudi::Property<bool> m_useBranchStopper{this, "UseBranchStopper", false, "Enable the CKF branch stopper."};
  Gaudi::Property<int> m_bsMaxHoles{this, "BranchStopper_MaxHoles", 2, "Stop a branch above this many holes."};
  Gaudi::Property<int> m_bsMaxOutliers{this, "BranchStopper_MaxOutliers", 2, "Stop a branch above this many outliers."};
  Gaudi::Property<int> m_bsMinMeasurements{
      this, "BranchStopper_MinMeasurements", 6,
      "When stopping, keep the branch if it has at least this many measurements, otherwise drop it."};
  Gaudi::Property<double> m_bsPtMin{this, "BranchStopper_PtMin", 0.0,
                                    "Drop a branch with |pT| (GeV) below this; <=0 disables."};
  Gaudi::Property<int> m_bsPtMinMeasurements{this, "BranchStopper_PtMinMeasurements", 3,
                                             "Minimum measurements before the pT branch stop is applied."};

  Gaudi::Property<int> m_tsMinMeasurements{this, "TrackSelector_MinMeasurements", -1,
                                           "Acts::TrackSelector: minimum measurements per track (< 0: no selection)."};
  ///@}

  /// @name Seed deduplication (ACTS Examples' seedDeduplication)
  ///@{
  Gaudi::Property<bool> m_seedDeduplication{
      this, "SeedDeduplication", false,
      "Skip the CKF for a seed whose three hits are all on a track already found from an earlier seed. Acts on the "
      "seeds of one CKF task: the whole event with NumThreads = 1, otherwise each of a fixed set of contiguous "
      "blocks of seeding-grid groups (about one per thread), so the result depends on NumThreads. Skipped seeds are "
      "not written to OutputSeedCollection."};
  Gaudi::Property<unsigned int> m_seedDeduplicationMinMeasurements{
      this, "SeedDeduplication_MinMeasurements", 0,
      "Only tracks with at least this many measurements mark seeds as covered; 0 = every output track."};
  ///@}
  ///@}

  /// @name Seeding layer selection
  ///@{
  Gaudi::Property<std::vector<std::string>> m_seedingSensorsCellIDs{
      this, "SeedingSensorsCellIDs", m_default_empty_vec,
      "CellIDSelector selection strings for seed space-point filtering. "
      "Each entry is a comma-separated list of field:value constraints (e.g. \"system:1,layer:2|3\"). "
      "Multiple entries are OR-ed together. Omitted fields act as wildcards."};
  ///@}

  /// @name Mini-doublets on double layers
  ///@{
  Gaudi::Property<std::vector<std::string>> m_miniDoubletLayers{
      this, "MiniDoublet_Layers", m_default_empty_vec,
      "Double layers on which seeding space points need a partner hit. Each entry is "
      "\"<seeding sensors>;<partner sensors>\", both in the SeedingSensorsCellIDs syntax. A seeding space point on "
      "the first sensors is kept only if a hit on the second sensors forms a mini-doublet with it. Empty: no "
      "requirement."};
  Gaudi::Property<float> m_miniDoubletPtMin{this, "MiniDoublet_PtMin", 1.0,
                                            "Minimum pT of a mini-doublet, from its azimuthal offset [GeV]."};
  Gaudi::Property<float> m_miniDoubletZ0Max{this, "MiniDoublet_Z0Max", 6.0,
                                            "Maximum |z0| of the straight line through a mini-doublet [mm]."};
  Gaudi::Property<float> m_miniDoubletNSigma{this, "MiniDoublet_NSigma", 3.0,
                                             "Hit resolution tolerance of the mini-doublet windows, in sigmas."};
  ///@}

  /// @name Multi-threading
  ///@{
  Gaudi::Property<int> m_numThreads{this, "NumThreads", 1, "Number of threads for internal TBB parallelism."};
  ///@}

  SmartIF<IActsGeoSvc> m_actsGeoSvc;

  k4ActsTracking::CellIDSelector m_seedSelector{};
  /// (seeding sensors, partner sensors) per MiniDoublet_Layers entry
  std::vector<std::pair<k4ActsTracking::CellIDSelector, k4ActsTracking::CellIDSelector>> m_miniDoubletSelectors{};
  mutable std::atomic<std::size_t> m_nMiniDoubletCandidates{0};
  mutable std::atomic<std::size_t> m_nMiniDoubletKept{0};

  std::vector<std::pair<k4ActsTracking::CellIDSelector, double>> m_hitTimeResolutionSelectors{};

  /// Acts::TrackSelector configuration from TrackSelector_MinMeasurements, if set.
  std::optional<Acts::TrackSelector::Config> makeTrackSelectorConfig() const {
    if (m_tsMinMeasurements < 0) {
      return std::nullopt;
    }
    Acts::TrackSelector::Config cfg;
    cfg.minMeasurements = m_tsMinMeasurements;
    return cfg;
  }

  bool usesHitTimeResolutions() const {
    return m_useHitTimeInCKF || m_seedFinding_doubletTimeCutNSigma > 0.0f || m_seedFinding_tripletTimeChi2Max > 0.0f;
  }

  /// Time resolution (ns) of the hit: its time error, else the matching HitTimeResolutions entry.
  double hitTimeResolutionFor(const edm4hep::TrackerHitPlane& hit) const {
    if (hit.getTimeError() > 0) {
      return hit.getTimeError();
    }
    for (const auto& [selector, resolution] : m_hitTimeResolutionSelectors) {
      if (selector.accept(hit.getCellID())) {
        return resolution;
      }
    }
    throw std::runtime_error(fmt::format("CKFTrackingAlg: hit with cellID {} has no time error and no "
                                         "HitTimeResolutions selection matches it",
                                         hit.getCellID()));
  }

  // Shared Combinatorial Kalman Filter, built once in initialize() (the
  // propagators/CKF depend only on geometry+field) and reused read-only across
  // events and threads.
  std::optional<ACTSTracking::CKFRunner> m_ckfRunner{};

  // Calorimeter-face extrapolation monitoring, updated by the shared CKFRunner
  // and summarised in finalize().
  ACTSTracking::CaloExtrapMonitor m_caloMonitor{};

  mutable std::mutex m_seedMutex{};
  mutable std::mutex m_trackMutex{};
};

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

CKFTrackingAlg::CKFTrackingAlg(const std::string& name, ISvcLocator* svcLoc)
    : MultiTransformer(name, svcLoc,
                       {KeyValue("InputTrackerHitCollection", "TrackerHits"),
                        KeyValue("InputTrackerHitRelationCollection", "TrackerHitRelations")},
                       {KeyValue("OutputSeedCollection", "SeedTracks"), KeyValue("OutputTrackCollection", "Tracks")}) {}

StatusCode CKFTrackingAlg::initialize() {
  m_actsGeoSvc = svcLoc()->service<IActsGeoSvc>("ActsGeoSvc");
  K4_GAUDI_CHECK(m_actsGeoSvc);

  m_seedSelector =
      k4ActsTracking::CellIDSelector(m_actsGeoSvc->cellIDEncodingString(), m_seedingSensorsCellIDs.value());

  m_miniDoubletSelectors.reserve(m_miniDoubletLayers.value().size());
  for (const std::string& entry : m_miniDoubletLayers.value()) {
    const auto sep = entry.find(';');
    if (sep == std::string::npos || entry.find(';', sep + 1) != std::string::npos) {
      error() << "MiniDoublet_Layers entry '" << entry << "' must be \"<seeding sensors>;<partner sensors>\"" << endmsg;
      return StatusCode::FAILURE;
    }
    const std::string& enc = m_actsGeoSvc->cellIDEncodingString();
    m_miniDoubletSelectors.emplace_back(k4ActsTracking::CellIDSelector(enc, {entry.substr(0, sep)}),
                                        k4ActsTracking::CellIDSelector(enc, {entry.substr(sep + 1)}));
  }

  if (m_seedingMode.value() != "Cylindrical" && m_seedingMode.value() != "Telescope") {
    error() << "Unknown SeedingMode '" << m_seedingMode.value() << "'; expected \"Cylindrical\" or \"Telescope\"."
            << endmsg;
    return StatusCode::FAILURE;
  }

  std::vector<std::string> selections;
  for (const auto& [selection, resolution] : m_hitTimeResolutions.value()) {
    if (!(resolution > 0.0) || !std::isfinite(resolution)) {
      error() << "HitTimeResolutions[" << selection << "] must be finite and > 0, got " << resolution << endmsg;
      return StatusCode::FAILURE;
    }
    m_hitTimeResolutionSelectors.emplace_back(
        k4ActsTracking::CellIDSelector(m_actsGeoSvc->cellIDEncodingString(), {selection}), resolution);
    selections.push_back(selection);
  }
  for (std::size_t i = 0; i < m_hitTimeResolutionSelectors.size(); ++i) {
    for (std::size_t j = i + 1; j < m_hitTimeResolutionSelectors.size(); ++j) {
      if (m_hitTimeResolutionSelectors[i].first.overlaps(m_hitTimeResolutionSelectors[j].first)) {
        error() << "HitTimeResolutions selections \"" << selections[i] << "\" and \"" << selections[j] << "\" overlap"
                << endmsg;
        return StatusCode::FAILURE;
      }
    }
  }

  if (!(m_timeBetaHypothesis > 0.0 && m_timeBetaHypothesis <= 1.0)) {
    error() << "TimeBetaHypothesis must be in (0, 1], got " << m_timeBetaHypothesis.value() << endmsg;
    return StatusCode::FAILURE;
  }
  if (m_timeBetaHypothesis != 1.0) {
    info() << "Hit times shifted for a beta = " << m_timeBetaHypothesis.value() << " particle from the origin"
           << (usesHitTimeResolutions() ? "" : " (no effect: no hit time is used)") << endmsg;
  }

  // Apply deltaR fallback defaults
  if (m_seedFinding_deltaRMinTop == 0.f)
    m_seedFinding_deltaRMinTop = m_seedFinding_deltaRMin;
  if (m_seedFinding_deltaRMaxTop == 0.f)
    m_seedFinding_deltaRMaxTop = m_seedFinding_deltaRMax;
  if (m_seedFinding_deltaRMinBottom == 0.f)
    m_seedFinding_deltaRMinBottom = m_seedFinding_deltaRMin;
  if (m_seedFinding_deltaRMaxBottom == 0.f)
    m_seedFinding_deltaRMaxBottom = m_seedFinding_deltaRMax;

  // The CKF, IP-perigee and calorimeter-face propagators are built per event by
  // the shared ACTSTracking::CKFRunner (they are cheap to wire up and bind to
  // the event-local measurements/source links). Warn once here if calorimeter
  // extrapolation was requested but the geometry provides no calo-face surfaces.
  if (m_extrapolateToCalo && m_actsGeoSvc->caloSurfaceGeoIds().empty()) {
    warning() << "ExtrapolateToCalo requested but ActsGeoSvc provides no calorimeter-face surfaces; "
                 "no AtCalorimeter track states will be produced."
              << endmsg;
  }
  if (m_addEndcapCaloState && !m_extrapolateToCalo) {
    error() << "AddEndcapCaloState requested but ExtrapolateToCalo is off; no AtCalorimeter track states "
               "are produced at all, so the setting has no effect."
            << endmsg;
    return StatusCode::FAILURE;
  } else if (m_addEndcapCaloState && m_actsGeoSvc->caloEndcapSurfaceGeoIds().empty()) {
    warning() << "AddEndcapCaloState requested but ActsGeoSvc provides no calorimeter endcap surfaces; "
                 "every track will keep a single AtCalorimeter state."
              << endmsg;
  }

  // In telescope mode the tracks run almost parallel to the beamline, so the
  // default perigee (a line along z) is unreachable. Extrapolate the AtIP state
  // to a plane perpendicular to the beam at Telescope_ReferenceZ instead; every
  // forward track crosses it, and D0/Z0 then read as the track's (x, y) there.
  std::shared_ptr<const Acts::Surface> referenceSurface; // null => CKFRunner keeps the beamline perigee
  if (m_seedingMode.value() == "Telescope") {
    // Unbounded plane at z = Telescope_ReferenceZ with its normal along the beam
    // (identity rotation => local z = global z), so any forward track crosses it.
    Acts::Transform3 refTransform = Acts::Transform3::Identity();
    refTransform.translation() = Acts::Vector3(0, 0, m_telescope_referenceZ * Acts::UnitConstants::mm);
    referenceSurface = Acts::Surface::makeShared<Acts::PlaneSurface>(refTransform);
  }

  m_ckfRunner.emplace(*m_actsGeoSvc, ACTSTracking::CKFRunner::Config{
                                         .chi2CutOff = m_CKF_chi2CutOff,
                                         .numMeasurementsCutOff = m_CKF_numMeasurementsCutOff,
                                         .chi2CutOffOutlier = m_CKF_chi2CutOffOutlier,
                                         .propagateBackward = m_propagateBackward,
                                         .extrapolateToCalo = m_extrapolateToCalo,
                                         .maxSteps = m_maxPropagationSteps,
                                         .addEndcapCaloState = m_addEndcapCaloState,
                                         .useBranchStopper = m_useBranchStopper,
                                         .bsMaxHoles = m_bsMaxHoles,
                                         .bsMaxOutliers = m_bsMaxOutliers,
                                         .bsMinMeasurements = m_bsMinMeasurements,
                                         .bsPtMin = m_bsPtMin,
                                         .bsPtMinMeasurements = m_bsPtMinMeasurements,
                                         .doTwoWayCKF = m_doTwoWayCKF,
                                         .inflateCovarianceTwoWay = m_inflateCovarianceTwoWay,
                                         .twoWayInflateCovarianceFactor = m_twoWayInflateCovarianceFactor,
                                         .seedDeduplication = m_seedDeduplication,
                                         .seedDeduplicationMinMeasurements = m_seedDeduplicationMinMeasurements,
                                         .referenceSurface = referenceSurface,
                                         .trackSelector = makeTrackSelectorConfig()});

  return StatusCode::SUCCESS;
}

StatusCode CKFTrackingAlg::finalize() {
  if (!m_miniDoubletSelectors.empty()) {
    const std::size_t n = m_nMiniDoubletCandidates.load();
    info() << fmt::format("Mini-doublets: kept {} of {} seeding space points on double layers ({:.1f}%)",
                          m_nMiniDoubletKept.load(), n, n > 0 ? 100.0 * m_nMiniDoubletKept.load() / n : 0.0)
           << endmsg;
  }
  if (m_extrapolateToCalo) {
    info() << m_caloMonitor.summary() << endmsg;
  }
  if (m_seedDeduplication && m_ckfRunner) {
    info() << m_ckfRunner->seedDeduplicationSummary() << endmsg;
  }
  if (m_doTwoWayCKF && m_ckfRunner) {
    info() << m_ckfRunner->twoWaySummary() << endmsg;
  }
  return StatusCode::SUCCESS;
}

std::tuple<edm4hep::TrackCollection, edm4hep::TrackCollection>
CKFTrackingAlg::operator()(const edm4hep::TrackerHitPlaneCollection& trackerHitCollection,
                           const edm4hep::TrackerHitSimTrackerHitLinkCollection& /*trackerHitRelations*/) const {
  edm4hep::TrackCollection seedCollection;
  edm4hep::TrackCollection trackCollection;

  // Default-construct ACTS contexts
  const Acts::GeometryContext geoCtx = Acts::GeometryContext::dangerouslyDefaultConstruct();
  const Acts::MagneticFieldContext magCtx{};

  ACTSTracking::SourceLinkContainer sourceLinks;
  ACTSTracking::MeasurementContainer measurements;
  ACTSTracking::HitContainer hits;
  std::vector<SeedInput> seedInputs;
  std::vector<std::vector<MiniDoubletPartner>> miniDoubletPartners(m_miniDoubletSelectors.size());

  // Build measurements + source links for all hits (shared with the other CKF
  // algorithms); for seed-selected surfaces also record a seeding space point
  // (global position + rho/z variance) for the triplet seeder.
  ACTSTracking::prepareTrackerHits(
      *this, *m_actsGeoSvc, geoCtx, trackerHitCollection, measurements, sourceLinks, hits, m_numThreads.value(),
      [&](const edm4hep::TrackerHitPlane& hit, const ACTSTracking::SourceLink& sourceLink,
          const Acts::Vector3& globalPos, const Acts::Surface& surface, const Acts::SquareMatrix2& localCov) {
        const auto cellID = hit.getCellID();
        const float sigma = static_cast<float>(std::sqrt(std::max(localCov(0, 0), localCov(1, 1))));
        int miniDoubletLayer = -1;
        for (std::size_t k = 0; k < m_miniDoubletSelectors.size(); ++k) {
          if (miniDoubletLayer < 0 && m_miniDoubletSelectors[k].first.accept(cellID)) {
            miniDoubletLayer = static_cast<int>(k);
          }
          if (m_miniDoubletSelectors[k].second.accept(cellID)) {
            const float px = static_cast<float>(globalPos[Acts::ePos0]);
            const float py = static_cast<float>(globalPos[Acts::ePos1]);
            miniDoubletPartners[k].push_back(
                {std::hypot(px, py), std::atan2(py, px), static_cast<float>(globalPos[Acts::ePos2]), sigma});
          }
        }
        if (!m_seedSelector.accept(cellID)) {
          return;
        }
        Acts::RotationMatrix3 rotLocalToGlobal = surface.referenceFrame(geoCtx, globalPos, {0, 0, 0});

        // Jacobian from global (x,y,z) to (rho, z)
        double x = globalPos[Acts::ePos0];
        double y = globalPos[Acts::ePos1];
        double scale = 1 / std::hypot(x, y);
        Acts::Matrix<2, 3> jacXyzToRhoZ = Acts::Matrix<2, 3>::Zero();
        jacXyzToRhoZ(0, Acts::ePos0) = scale * x;
        jacXyzToRhoZ(0, Acts::ePos1) = scale * y;
        jacXyzToRhoZ(1, Acts::ePos2) = 1;
        const auto jac = jacXyzToRhoZ * rotLocalToGlobal.block<3, 2>(Acts::ePos0, Acts::ePos0);
        const auto var = (jac * localCov * jac.transpose()).diagonal();

        SeedInput sp;
        sp.x = static_cast<float>(globalPos[Acts::ePos0]);
        sp.y = static_cast<float>(globalPos[Acts::ePos1]);
        sp.z = static_cast<float>(globalPos[Acts::ePos2]);
        sp.r = std::hypot(sp.x, sp.y);
        sp.phi = std::atan2(sp.y, sp.x);
        sp.varR = static_cast<float>(m_seedFinding_spacePointVarianceScale * var[0]);
        sp.varZ = static_cast<float>(m_seedFinding_spacePointVarianceScale * var[1]);
        sp.t = static_cast<float>(ACTSTracking::hitTime(hit, m_timeBetaHypothesis.value()));
        sp.varT = usesHitTimeResolutions()
                      ? static_cast<float>(std::pow(hitTimeResolutionFor(hit) * Acts::UnitConstants::ns, 2))
                      : 0.f;
        sp.sourceLink = sourceLink;
        sp.sigma = sigma;
        sp.miniDoubletLayer = miniDoubletLayer;
        seedInputs.push_back(sp);
      },
      m_useHitTimeInCKF.value(), [this](const edm4hep::TrackerHitPlane& hit) { return hitTimeResolutionFor(hit); },
      m_timeBetaHypothesis.value());

  debug() << fmt::format("Created {} sourceLinks and {} space points for seeding", sourceLinks.size(),
                         seedInputs.size())
          << endmsg;

  Acts::MagneticFieldProvider::Cache magCache = m_actsGeoSvc->magneticField()->makeCache(magCtx);

  // Telescope (straight-line) seeding path. Kept fully separate from the
  // cylindrical seeder below so collider/barrel clients see no behaviour change.
  if (m_seedingMode.value() == "Telescope") {
    runTelescopeSeeding(seedInputs, measurements, sourceLinks, hits, seedCollection, trackCollection, magCache);
    debug() << "Track Collection Size: " << trackCollection.size() << endmsg;
    return std::make_tuple(std::move(seedCollection), std::move(trackCollection));
  }

  static const Acts::Vector3 zeropos(0, 0, 0);

  const float bFieldInZ = (*m_actsGeoSvc->magneticField()->getField(zeropos, magCache))[2];
  if (!m_miniDoubletSelectors.empty()) {
    filterMiniDoublets(seedInputs, miniDoubletPartners, bFieldInZ);
  }
  const float cotThetaMax = 7.40627f; // ~2.7 η
  const float minPt = m_seedFinding_minPt * Acts::UnitConstants::MeV;
  const float impactMax = m_seedFinding_impactMax * Acts::UnitConstants::mm;
  const float collisionRegion = m_seedFinding_collisionRegion;

  // -------------------------------------------------------------------------
  // Seeding grid (SoA): bin the seed space points in (phi, z, r).
  // -------------------------------------------------------------------------
  Acts::CylindricalSpacePointGrid::Config gridCfg;
  gridCfg.minPt = minPt;
  gridCfg.rMin = 0.f;
  gridCfg.rMax = m_seedFinding_rMax;
  gridCfg.zMin = -m_seedFinding_zMax;
  gridCfg.zMax = m_seedFinding_zMax;
  // The phi (and default z) bins must span the largest doublet dR, else top or
  // bottom candidates beyond DeltaRMax land outside the neighbouring bins.
  gridCfg.deltaRMax = std::max(
      {m_seedFinding_deltaRMax.value(), m_seedFinding_deltaRMaxTop.value(), m_seedFinding_deltaRMaxBottom.value()});
  gridCfg.cotThetaMax = cotThetaMax;
  gridCfg.impactMax = impactMax;
  gridCfg.bFieldInZ = bFieldInZ;
  if (!m_seedFinding_zBinEdges.empty()) {
    gridCfg.zBinEdges.resize(m_seedFinding_zBinEdges.size());
    for (std::size_t k = 0; k < m_seedFinding_zBinEdges.size(); k++) {
      float pos = std::atof(m_seedFinding_zBinEdges[k].c_str());
      if (pos >= gridCfg.zMin && pos < gridCfg.zMax) {
        gridCfg.zBinEdges[k] = pos;
      } else {
        warning() << "Wrong parameter SeedFinding_zBinEdges; default used" << endmsg;
        gridCfg.zBinEdges.clear();
        break;
      }
    }
  }
  gridCfg.bottomBinFinder = Acts::GridBinFinder<3>{m_phiBottomBinLen.value(), m_zBottomBinLen.value(), 0};
  gridCfg.topBinFinder = Acts::GridBinFinder<3>{m_phiTopBinLen.value(), m_zTopBinLen.value(), 0};

  Acts::CylindricalSpacePointGrid grid(gridCfg, Acts::getDefaultLogger("CKFSeedingGrid", Acts::Logging::WARNING));

  for (std::size_t i = 0; i < seedInputs.size(); ++i) {
    const SeedInput& sp = seedInputs[i];
    grid.insert(static_cast<Acts::SpacePointIndex>(i), sp.phi, sp.z, sp.r);
  }

  // Sort each bin by radius, as required by the radius-sorted doublet finders.
  for (std::size_t i = 0; i < grid.numberOfBins(); ++i) {
    std::ranges::sort(grid.at(i), [&](const Acts::SpacePointIndex& a, const Acts::SpacePointIndex& b) {
      return seedInputs[a].r < seedInputs[b].r;
    });
  }

  // -------------------------------------------------------------------------
  // Build the SoA space point container in grid-bin order so that every bin
  // maps to a contiguous index range, as expected by the triplet seeder.
  // -------------------------------------------------------------------------
  Acts::SpacePointContainer spacePoints(Acts::SpacePointColumns::SourceLinks | Acts::SpacePointColumns::PackedXY |
                                        Acts::SpacePointColumns::PackedZR | Acts::SpacePointColumns::VarianceZ |
                                        Acts::SpacePointColumns::VarianceR | Acts::SpacePointColumns::Time |
                                        Acts::SpacePointColumns::VarianceT);
  spacePoints.reserve(grid.numberOfSpacePoints());
  std::vector<Acts::SpacePointIndexRange> gridSpacePointRanges;
  gridSpacePointRanges.reserve(grid.numberOfBins());
  for (std::size_t i = 0; i < grid.numberOfBins(); ++i) {
    std::uint32_t begin = spacePoints.size();
    for (Acts::SpacePointIndex spIndex : grid.at(i)) {
      const SeedInput& in = seedInputs[spIndex];
      auto newSp = spacePoints.createSpacePoint();
      newSp.xy() = {in.x, in.y};
      newSp.zr() = {in.z, in.r};
      newSp.varianceR() = in.varR;
      newSp.varianceZ() = in.varZ;
      newSp.time() = in.t;
      newSp.varianceT() = in.varT;
      std::array<Acts::SourceLink, 1> sls{Acts::SourceLink{in.sourceLink}};
      newSp.assignSourceLinks(sls);
    }
    std::uint32_t end = spacePoints.size();
    gridSpacePointRanges.emplace_back(begin, end);
  }

  // Radius range, exploiting the per-bin radius sorting performed above.
  float minRange = std::numeric_limits<float>::max();
  float maxRange = std::numeric_limits<float>::lowest();
  for (const Acts::SpacePointIndexRange& range : gridSpacePointRanges) {
    if (range.first == range.second)
      continue;
    minRange = std::min(spacePoints[range.first].zr()[1], minRange);
    maxRange = std::max(spacePoints[range.second - 1].zr()[1], maxRange);
  }

  // Variable middle space point radial region of interest.
  const float deltaRMiddleMinSPRange = m_seedFinding_deltaRMiddleMinSPRange;
  const float deltaRMiddleMaxSPRange = m_seedFinding_deltaRMiddleMaxSPRange;
  const std::pair<float, float> rMiddleSPRange{std::floor(minRange / 2) * 2 + deltaRMiddleMinSPRange,
                                               std::floor(maxRange / 2) * 2 - deltaRMiddleMaxSPRange};

  // -------------------------------------------------------------------------
  // Doublet / triplet finders and seed filter.
  // -------------------------------------------------------------------------
  Acts::DoubletSeedFinder::Config bottomFinderCfg;
  bottomFinderCfg.spacePointsSortedByRadius = true;
  bottomFinderCfg.candidateDirection = Acts::Direction::Backward();
  bottomFinderCfg.deltaRMin = m_seedFinding_deltaRMinBottom;
  bottomFinderCfg.deltaRMax = m_seedFinding_deltaRMaxBottom;
  bottomFinderCfg.impactMax = impactMax;
  bottomFinderCfg.collisionRegionMin = -collisionRegion;
  bottomFinderCfg.collisionRegionMax = collisionRegion;
  bottomFinderCfg.cotThetaMax = cotThetaMax;
  bottomFinderCfg.minPt = minPt;
  bottomFinderCfg.interactionPointCut = m_seedFinding_interactionPointCut;
  if (m_seedFinding_deltaZMax > 0.0f) {
    bottomFinderCfg.deltaZMin = -m_seedFinding_deltaZMax;
    bottomFinderCfg.deltaZMax = m_seedFinding_deltaZMax;
  }
  if (m_seedFinding_doubletTimeCutNSigma > 0.0f) {
    bottomFinderCfg.useTime = true;
    bottomFinderCfg.timeCutNSigma = m_seedFinding_doubletTimeCutNSigma;
  }
  auto bottomFinder =
      Acts::DoubletSeedFinder::create(Acts::DoubletSeedFinder::DerivedConfig(bottomFinderCfg, bFieldInZ));

  Acts::DoubletSeedFinder::Config topFinderCfg = bottomFinderCfg;
  topFinderCfg.candidateDirection = Acts::Direction::Forward();
  topFinderCfg.deltaRMin = m_seedFinding_deltaRMinTop;
  topFinderCfg.deltaRMax = m_seedFinding_deltaRMaxTop;
  auto topFinder = Acts::DoubletSeedFinder::create(Acts::DoubletSeedFinder::DerivedConfig(topFinderCfg, bFieldInZ));

  Acts::TripletSeedFinder::Config tripletFinderCfg;
  tripletFinderCfg.useStripInfo = false;
  tripletFinderCfg.sortedByCotTheta = true;
  tripletFinderCfg.minPt = minPt;
  tripletFinderCfg.sigmaScattering = m_seedFinding_sigmaScattering;
  tripletFinderCfg.radLengthPerSeed = m_seedFinding_radLengthPerSeed;
  tripletFinderCfg.impactMax = impactMax;
  if (m_seedFinding_tripletTimeChi2Max > 0.0f) {
    tripletFinderCfg.useTime = true;
    tripletFinderCfg.timeChi2Max = m_seedFinding_tripletTimeChi2Max;
  }
  auto tripletFinder =
      Acts::TripletSeedFinder::create(Acts::TripletSeedFinder::DerivedConfig(tripletFinderCfg, bFieldInZ));

  Acts::BroadTripletSeedFilter::Config filterCfg;
  filterCfg.deltaInvHelixDiameter = m_seedFilter_deltaInvHelixDiameter;
  filterCfg.deltaRMin = m_seedFinding_deltaRMin;
  filterCfg.compatSeedWeight = m_seedFilter_compatSeedWeight;
  filterCfg.impactWeightFactor = m_seedFilter_impactWeightFactor;
  filterCfg.zOriginWeightFactor = m_seedFilter_zOriginWeightFactor;
  filterCfg.maxSeedsPerSpM = m_seedFilter_maxSeedsPerSpM;
  filterCfg.compatSeedLimit = m_seedFilter_compatSeedLimit;
  filterCfg.seedWeightIncrement = m_seedFilter_seedWeightIncrement;
  filterCfg.numSeedIncrement = m_seedFilter_numSeedIncrement;
  filterCfg.absDeltaEtaWeightFactor = m_seedFilter_absDeltaEtaWeightFactor;
  filterCfg.absDeltaEtaMinImpact = m_seedFilter_absDeltaEtaMinImpact;
  filterCfg.seedConfirmation = m_seedFilter_seedConfirmation;
  filterCfg.maxSeedsPerSpMConf = m_seedFilter_maxSeedsPerSpMConf;
  filterCfg.maxQualitySeedsPerSpMConf = m_seedFilter_maxQualitySeedsPerSpMConf;
  filterCfg.useDeltaRinsteadOfTopRadius = m_seedFilter_useDeltaRinsteadOfTopRadius;

  filterCfg.centralSeedConfirmationRange.zMinSeedConf = m_centralSeedConf_zMin;
  filterCfg.centralSeedConfirmationRange.zMaxSeedConf = m_centralSeedConf_zMax;
  filterCfg.centralSeedConfirmationRange.rMaxSeedConf = m_centralSeedConf_rMax;
  filterCfg.centralSeedConfirmationRange.nTopForLargeR = m_centralSeedConf_nTopForLargeR;
  filterCfg.centralSeedConfirmationRange.nTopForSmallR = m_centralSeedConf_nTopForSmallR;
  filterCfg.centralSeedConfirmationRange.seedConfMinBottomRadius = m_centralSeedConf_minBottomRadius;
  filterCfg.centralSeedConfirmationRange.seedConfMaxZOrigin = m_centralSeedConf_maxZOrigin;
  filterCfg.centralSeedConfirmationRange.minImpactSeedConf = m_centralSeedConf_minImpact;

  filterCfg.forwardSeedConfirmationRange.zMinSeedConf = m_forwardSeedConf_zMin;
  filterCfg.forwardSeedConfirmationRange.zMaxSeedConf = m_forwardSeedConf_zMax;
  filterCfg.forwardSeedConfirmationRange.rMaxSeedConf = m_forwardSeedConf_rMax;
  filterCfg.forwardSeedConfirmationRange.nTopForLargeR = m_forwardSeedConf_nTopForLargeR;
  filterCfg.forwardSeedConfirmationRange.nTopForSmallR = m_forwardSeedConf_nTopForSmallR;
  filterCfg.forwardSeedConfirmationRange.seedConfMinBottomRadius = m_forwardSeedConf_minBottomRadius;
  filterCfg.forwardSeedConfirmationRange.seedConfMaxZOrigin = m_forwardSeedConf_maxZOrigin;
  filterCfg.forwardSeedConfirmationRange.minImpactSeedConf = m_forwardSeedConf_minImpact;

  auto seedingLogger = Acts::getDefaultLogger("CKFSeeding", Acts::Logging::WARNING);

  // The triplet seeder itself is stateless: all per-event scratch lives in the
  // Cache argument, so a single const instance is shared across threads.
  const Acts::TripletSeeder seeder(seedingLogger->clone());

  // Collect the binned groups up front so they can be processed in parallel.
  using GroupValue = std::decay_t<decltype(*grid.binnedGroup().begin())>;
  std::vector<GroupValue> groups;
  groups.reserve(grid.numberOfBins());
  for (const auto& group : grid.binnedGroup()) {
    groups.push_back(group);
  }

  // -------------------------------------------------------------------------
  // Seeding and CKF track finding, parallelised over the grid groups. Each
  // task owns its seeder cache, seed filter (with its own state/cache), seed
  // container and magnetic-field cache; the shared edm4hep collections are
  // guarded by mutexes (m_seedMutex / m_trackMutex).
  // -------------------------------------------------------------------------
  // Visibility: count distinct TBB worker threads that actually enter the
  // parallel body. If the reported count stays at 1 even with NumThreads>1,
  // the arena did not get workers (usually a global TBB concurrency limit
  // imposed by the enclosing Gaudi scheduler).
  std::atomic<int> ckfActiveThreads{0};
  tbb::enumerable_thread_specific<bool> ckfThreadInit;

  auto parallelSeedingAndTracking = [&](const tbb::blocked_range<size_t>& r) {
    auto& initialized = ckfThreadInit.local();
    if (!initialized) {
      initialized = true;
      debug() << "CKF parallel thread #" << ++ckfActiveThreads << " started (of " << m_numThreads.value()
              << " requested)" << endmsg;
    }

    // The magnetic-field cache is mutated on every field lookup, so each
    // parallel invocation needs its own cache rather than sharing one.
    Acts::MagneticFieldProvider::Cache localMagCache = m_actsGeoSvc->magneticField()->makeCache(magCtx);

    Acts::TripletSeeder::Cache seederCache;
    Acts::BroadTripletSeedFilter::State filterState;
    Acts::BroadTripletSeedFilter::Cache filterCache;
    Acts::BroadTripletSeedFilter seedFilter(filterCfg, filterState, filterCache, *seedingLogger);

    Acts::SeedContainer seeds;
    seeds.assignSpacePointContainer(spacePoints);

    std::vector<Acts::SpacePointContainer::ConstRange> bottomSpRanges;
    std::vector<Acts::SpacePointContainer::ConstRange> topSpRanges;

    for (size_t i = r.begin(); i != r.end(); ++i) {
      const auto& [bottom, middle, top] = groups[i];

      Acts::SpacePointContainer::ConstRange middleSpRange =
          spacePoints.range(gridSpacePointRanges.at(middle)).asConst();
      if (middleSpRange.empty())
        continue;

      bottomSpRanges.clear();
      for (const auto b : bottom) {
        bottomSpRanges.push_back(spacePoints.range(gridSpacePointRanges.at(b)).asConst());
      }
      topSpRanges.clear();
      for (const auto t : top) {
        topSpRanges.push_back(spacePoints.range(gridSpacePointRanges.at(t)).asConst());
      }

      seeder.createSeedsFromGroups(seederCache, *bottomFinder, *topFinder, *tripletFinder, seedFilter, spacePoints,
                                   bottomSpRanges, middleSpRange, topSpRanges, rMiddleSPRange, seeds);
    }

    // Convert this task's seeds into bound track parameters and seed tracks.
    std::vector<ACTSTracking::SeedMeasurements> seedMeasurements;
    std::vector<ACTSTracking::PendingSeedTrack> seedTracks;
    std::vector<Acts::BoundTrackParameters> paramseeds =
        seedsToParameters(seeds, spacePoints, hits, localMagCache, seedMeasurements, seedTracks);

    // Seeds skipped by seed deduplication are not written to the seed collection.
    std::vector<char> seedSkipped;
    if (m_runCKF) {
      m_ckfRunner->findTracks(*this, measurements, sourceLinks, hits, paramseeds, localMagCache, trackCollection,
                              m_trackMutex, &m_caloMonitor, &seedMeasurements, &seedSkipped);
    }
    ACTSTracking::appendSeedTracks(seedCollection, m_seedMutex, seedTracks, seedSkipped);
  };

  tbb::task_arena arena(m_numThreads.value());
  if (m_numThreads > 1 && m_seedDeduplication) {
    // Seed deduplication only acts within one task's seeds, so split the groups
    // into fixed contiguous blocks of at most ceil(groups / NumThreads) instead
    // of TBB's dynamic split, which would make the result depend on scheduling.
    // The groups run phi-major, so the seeds of one track mostly share a block.
    const std::size_t nThreads = static_cast<std::size_t>(m_numThreads.value());
    const std::size_t grain = std::max<std::size_t>(1, (groups.size() + nThreads - 1) / nThreads);
    arena.execute([&] {
      tbb::parallel_for(tbb::blocked_range<size_t>(0, groups.size(), grain), parallelSeedingAndTracking,
                        tbb::simple_partitioner());
    });
  } else if (m_numThreads > 1) {
    arena.execute([&] { tbb::parallel_for(tbb::blocked_range<size_t>(0, groups.size()), parallelSeedingAndTracking); });
  } else {
    parallelSeedingAndTracking(tbb::blocked_range<size_t>(0, groups.size()));
  }

  debug() << "CKF: " << ckfActiveThreads.load() << " thread(s) active for " << groups.size() << " seed groups"
          << endmsg;
  debug() << "Track Collection Size: " << trackCollection.size() << endmsg;
  return std::make_tuple(std::move(seedCollection), std::move(trackCollection));
}

std::vector<Acts::BoundTrackParameters>
CKFTrackingAlg::seedsToParameters(const Acts::SeedContainer& seeds, const Acts::SpacePointContainer& spacePoints,
                                  const ACTSTracking::HitContainer& hits, Acts::MagneticFieldProvider::Cache& magCache,
                                  std::vector<ACTSTracking::SeedMeasurements>& seedMeasurements,
                                  std::vector<ACTSTracking::PendingSeedTrack>& seedTracks) const {
  const Acts::GeometryContext geoCtx = Acts::GeometryContext::dangerouslyDefaultConstruct();

  std::vector<Acts::BoundTrackParameters> paramseeds;
  paramseeds.reserve(seeds.size());
  seedMeasurements.reserve(seeds.size());
  seedTracks.reserve(seeds.size());

  auto position = [](const Acts::ConstSpacePointProxy& sp) {
    return Acts::Vector3(sp.xy()[0], sp.xy()[1], sp.zr()[0]);
  };
  auto sourceLinkOf = [](const Acts::ConstSpacePointProxy& sp) -> const ACTSTracking::SourceLink& {
    return sp.sourceLinks()[0].get<ACTSTracking::SourceLink>();
  };

  for (const Acts::ConstSeedProxy& seed : seeds) {
    const std::span<const Acts::SpacePointIndex> spIndices = seed.spacePointIndices();
    if (spIndices.size() != 3) {
      continue;
    }

    const Acts::ConstSpacePointProxy bottomSp = spacePoints[spIndices[0]];
    const Acts::ConstSpacePointProxy middleSp = spacePoints[spIndices[1]];
    const Acts::ConstSpacePointProxy topSp = spacePoints[spIndices[2]];

    // PropagateBackward: start the (backward) CKF from the OUTER SP, so we need
    // bound parameters expressed on the top surface, not the bottom one.
    // Inside-out (default): start from the inner SP.
    const Acts::ConstSpacePointProxy& startSp = m_propagateBackward ? topSp : bottomSp;
    const ACTSTracking::SourceLink& startSL = sourceLinkOf(startSp);
    const Acts::Surface* surface = m_actsGeoSvc->trackingGeometry()->findSurface(startSL.geometryId());
    if (surface == nullptr) {
      warning() << "Surface with geoID " << startSL.geometryId() << " not found in tracking geometry" << endmsg;
      continue;
    }

    std::optional<Acts::BoundTrackParameters> paramseed = ACTSTracking::estimateSeedParameters(
        *this, *m_actsGeoSvc, geoCtx, *surface, position(bottomSp), position(middleSp), position(topSp),
        hits[startSL.index()], magCache, m_initialTrackError_pos, m_initialTrackError_phi, m_initialTrackError_lambda,
        m_initialTrackError_relP, m_initialTrackError_time, m_initialTrackError_qOverP, m_propagateBackward,
        m_timeBetaHypothesis.value());
    if (!paramseed) {
      continue;
    }
    paramseeds.push_back(*paramseed);
    seedMeasurements.push_back(
        {sourceLinkOf(bottomSp).index(), sourceLinkOf(middleSp).index(), sourceLinkOf(topSp).index()});

    auto seedTrackState = ACTSTracking::makeSeedTrackState(*this, *m_actsGeoSvc, geoCtx, *paramseed, magCache,
                                                           m_propagateBackward ? edm4hep::TrackState::AtLastHit
                                                                               : edm4hep::TrackState::AtFirstHit);

    seedTracks.push_back({seedTrackState,
                          {hits[sourceLinkOf(bottomSp).index()], hits[sourceLinkOf(middleSp).index()],
                           hits[sourceLinkOf(topSp).index()]}});

    debug() << "Seed Parameters" << std::endl << *paramseed << endmsg;
  }

  debug() << "Seeds found: " << paramseeds.size() << endmsg;
  return paramseeds;
}

void CKFTrackingAlg::filterMiniDoublets(std::vector<SeedInput>& seedInputs,
                                        std::vector<std::vector<MiniDoubletPartner>>& partners, float bFieldInZ) const {
  // Helix through the IP: radius R = pT / B, and between transverse radii r1, r2
  // the azimuth changes by |dphi| ~ |r2 - r1| / (2 R). A pT > PtMin pair has
  // |dphi| <= |r2 - r1| * B / (2 PtMin). The straight line through both hits in
  // r-z must point to |z0| < Z0Max.
  const double ptMin = m_miniDoubletPtMin * Acts::UnitConstants::GeV;
  const double halfCurvMax = std::abs(bFieldInZ) / (2 * ptMin);
  const double z0Max = m_miniDoubletZ0Max * Acts::UnitConstants::mm;
  const double nSigma = m_miniDoubletNSigma;
  // Pairs closer than this in r give no usable z0.
  constexpr double kMinDeltaR = 1 * Acts::UnitConstants::um;
  // Generous bound on |r2 - r1| within a double layer, only used to size the phi search window.
  constexpr double kMaxDeltaRFraction = 0.25;
  constexpr double kMaxDeltaROffset = 5 * Acts::UnitConstants::mm;

  for (auto& layer : partners) {
    std::ranges::sort(layer, {}, &MiniDoubletPartner::phi);
  }

  auto compatible = [&](const SeedInput& sp, const MiniDoubletPartner& o) {
    const double dr = o.r - sp.r;
    const double sigma2 = std::hypot(sp.sigma, o.sigma);
    if (std::abs(dr) < kMinDeltaR) {
      return false;
    }
    const double z0 = sp.z - sp.r * (o.z - sp.z) / dr;
    if (std::abs(z0) > z0Max + nSigma * sigma2 * sp.r / std::abs(dr)) {
      return false;
    }
    const double dphi = std::remainder(o.phi - sp.phi, 2 * std::numbers::pi);
    return std::abs(dphi) <= std::abs(dr) * halfCurvMax + nSigma * sigma2 / sp.r;
  };

  std::size_t nCandidates = 0;
  auto hasPartner = [&](const SeedInput& sp) {
    const double maxDr = kMaxDeltaRFraction * sp.r + kMaxDeltaROffset;
    const double window = maxDr * halfCurvMax + nSigma * 2 * sp.sigma / sp.r;
    return anyInPhiRange(partners[sp.miniDoubletLayer], sp.phi - window, sp.phi + window,
                         [&](const MiniDoubletPartner& o) { return compatible(sp, o); });
  };

  std::erase_if(seedInputs, [&](const SeedInput& sp) {
    if (sp.miniDoubletLayer < 0) {
      return false;
    }
    ++nCandidates;
    return !hasPartner(sp);
  });
  std::size_t nKept = 0;
  for (const SeedInput& sp : seedInputs) {
    nKept += sp.miniDoubletLayer >= 0;
  }
  m_nMiniDoubletCandidates += nCandidates;
  m_nMiniDoubletKept += nKept;
  debug() << fmt::format("Mini-doublets: kept {} of {} seeding space points on double layers", nKept, nCandidates)
          << endmsg;
}

void CKFTrackingAlg::runTelescopeSeeding(const std::vector<SeedInput>& seedInputs,
                                         const ACTSTracking::MeasurementContainer& measurements,
                                         const ACTSTracking::SourceLinkContainer& sourceLinks,
                                         const ACTSTracking::HitContainer& hits,
                                         edm4hep::TrackCollection& seedCollection,
                                         edm4hep::TrackCollection& trackCollection,
                                         Acts::MagneticFieldProvider::Cache& magCache) const {
  const Acts::GeometryContext geoCtx = Acts::GeometryContext::dangerouslyDefaultConstruct();

  // -------------------------------------------------------------------------
  // 1. Group the seed space points into layers along the beam (z) axis. The
  //    points are sorted by z and split into a new layer whenever the gap to
  //    the previous point exceeds the layer tolerance (telescope layers are
  //    well separated in z, so this greedy clustering is unambiguous).
  // -------------------------------------------------------------------------
  std::vector<std::size_t> order(seedInputs.size());
  std::iota(order.begin(), order.end(), 0);
  std::ranges::sort(order, [&](std::size_t a, std::size_t b) { return seedInputs[a].z < seedInputs[b].z; });

  std::vector<std::vector<std::size_t>> layers;
  for (std::size_t k : order) {
    if (layers.empty() ||
        std::abs(seedInputs[k].z - seedInputs[layers.back().back()].z) > m_telescope_layerZTolerance) {
      layers.emplace_back();
    }
    layers.back().push_back(k);
  }

  if (layers.size() < 3) {
    debug() << "Telescope seeding: only " << layers.size() << " layer(s) with seed hits (need >= 3); no seeds."
            << endmsg;
    return;
  }

  const double collinearityCut = m_telescope_collinearityCut;
  const double nominalP = m_telescope_nominalMomentum * Acts::UnitConstants::GeV;

  auto pos = [&](std::size_t i) { return Acts::Vector3(seedInputs[i].x, seedInputs[i].y, seedInputs[i].z); };

  std::vector<Acts::BoundTrackParameters> paramseeds;
  std::vector<ACTSTracking::SeedMeasurements> seedMeasurements;
  std::vector<ACTSTracking::PendingSeedTrack> seedTracks;

  // -------------------------------------------------------------------------
  // 2. Form straight-line triplets over consecutive layer triplets. For each
  //    bottom/top pair the middle hit closest to the bottom->top line is kept,
  //    accepted only if within the collinearity cut. This replaces the helix
  //    compatibility used by the cylindrical seeder.
  // -------------------------------------------------------------------------
  for (std::size_t l = 0; l + 2 < layers.size(); ++l) {
    const std::vector<std::size_t>& botLayer = layers[l];
    const std::vector<std::size_t>& midLayer = layers[l + 1];
    const std::vector<std::size_t>& topLayer = layers[l + 2];

    for (std::size_t bi : botLayer) {
      const Acts::Vector3 bottom = pos(bi);
      for (std::size_t ti : topLayer) {
        const Acts::Vector3 top = pos(ti);
        const double dz = top.z() - bottom.z();
        if (std::abs(dz) < 1e-6) {
          continue;
        }

        double bestResidual = collinearityCut;
        std::size_t bestMid = std::numeric_limits<std::size_t>::max();
        for (std::size_t mi : midLayer) {
          const Acts::Vector3 mid = pos(mi);
          const double t = (mid.z() - bottom.z()) / dz;
          const Acts::Vector3 pred = bottom + t * (top - bottom);
          const double resid = std::hypot(mid.x() - pred.x(), mid.y() - pred.y());
          if (resid < bestResidual) {
            bestResidual = resid;
            bestMid = mi;
          }
        }
        if (bestMid == std::numeric_limits<std::size_t>::max()) {
          continue;
        }

        // PropagateBackward: start the (backward) CKF from the top SP, as in
        // the cylindrical seeding path.
        const ACTSTracking::SourceLink& bottomSL = seedInputs[bi].sourceLink;
        const ACTSTracking::SourceLink& startSL = m_propagateBackward ? seedInputs[ti].sourceLink : bottomSL;
        const Acts::Surface* surface = m_actsGeoSvc->trackingGeometry()->findSurface(startSL.geometryId());
        if (surface == nullptr) {
          warning() << "Surface with geoID " << startSL.geometryId() << " not found in tracking geometry" << endmsg;
          continue;
        }

        std::optional<Acts::BoundTrackParameters> paramseed = estimateStraightLineSeedParameters(
            geoCtx, *surface, bottom, top, hits[startSL.index()], nominalP, m_initialTrackError_pos,
            m_initialTrackError_phi, m_initialTrackError_lambda, m_initialTrackError_relP, m_initialTrackError_time,
            m_initialTrackError_qOverP, m_propagateBackward, m_timeBetaHypothesis.value());
        if (!paramseed) {
          continue;
        }
        paramseeds.push_back(*paramseed);
        seedMeasurements.push_back(
            {bottomSL.index(), seedInputs[bestMid].sourceLink.index(), seedInputs[ti].sourceLink.index()});

        auto seedTrackState = ACTSTracking::makeSeedTrackState(*this, *m_actsGeoSvc, geoCtx, *paramseed, magCache,
                                                               m_propagateBackward ? edm4hep::TrackState::AtLastHit
                                                                                   : edm4hep::TrackState::AtFirstHit);
        seedTracks.push_back({seedTrackState,
                              {hits[bottomSL.index()], hits[seedInputs[bestMid].sourceLink.index()],
                               hits[seedInputs[ti].sourceLink.index()]}});
      }
    }
  }

  debug() << "Telescope seeding: found " << paramseeds.size() << " seeds across " << layers.size() << " layers."
          << endmsg;

  // Seeds skipped by seed deduplication are not written to the seed collection.
  std::vector<char> seedSkipped;
  if (m_runCKF) {
    m_ckfRunner->findTracks(*this, measurements, sourceLinks, hits, paramseeds, magCache, trackCollection, m_trackMutex,
                            &m_caloMonitor, &seedMeasurements, &seedSkipped);
  }
  ACTSTracking::appendSeedTracks(seedCollection, m_seedMutex, seedTracks, seedSkipped);
}

DECLARE_COMPONENT(CKFTrackingAlg);
