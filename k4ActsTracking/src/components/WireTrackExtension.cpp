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

// Original ALLEGROTracking implementation by Oliver Kortner and Julia Okfen
// (Max Planck Institute for Physics), 6 December 2026. See examples/allegro/README.md.

// Extension of silicon tracks into a wire tracker (ALLEGRO drift chamber or straw tube tracker) with ACTS.
//
// For every input silicon track:
//  1. ACTS Kalman refit of the silicon hits (DirectNavigator through the measurement planes and
//     passive material cylinders). This is also the silicon-only reference output.
//  2. Association of the SenseWireHits: the refitted track is propagated to the StrawSurface of each
//     candidate wire; a hit is accepted if | |d_pred| - r_drift | is compatible with the combined
//     uncertainty. The left/right sign of the drift radius is taken from the sign of d_pred.
//  3. Combined Kalman fit of silicon + wire measurements. A wire measurement is 1D (signed drift
//     radius, loc0 of the StrawSurface) or, optionally, 2D (+ coordinate along the wire, loc1).
//  4. Iteration: left/right re-assigned from the smoothed track, hits with a large unbiased chi2
//     removed, refit; until nothing changes or the maximum number of iterations is reached.
//  5. Optional (RecoverSiliconHits): search for silicon hits that the silicon pattern recognition
//     missed, with the combined track (e.g. the silicon-wrapper hit 2 m outside the vertex detector,
//     which ConformalTracking cannot attach reliably when the vertex lever arm is short). Candidates
//     are all silicon hits not on any input track; the prediction comes from the nearest smoothed
//     state inside the hit and is unbiased for the candidate, which is not in the fit. Accepted hits
//     (best per sensor, 2D chi2 < SiliconChi2Cut) are added and steps 3.-4. are repeated.
//
// Material: silicon sensors carry the material of their DD4hep surfaces; the bulk material of the
// wire tracker (gas, wires, tube walls) is put on the wire surfaces (WireLayerXOverX0); beam pipe,
// supports and walls are passive cylinders configured in the steering file. Passive cylinders must
// not be placed between wire layers: their position in the surface sequence is estimated with a
// different track than that of the wire surfaces, and a swapped order breaks the DirectNavigator.

#include "edm4hep/SenseWireHitCollection.h"
#include "edm4hep/TrackCollection.h"
#include "edm4hep/TrackerHitPlane.h"
#include "edm4hep/TrackerHitPlaneCollection.h"
#include "podio/UserDataCollection.h"

#include "Gaudi/Accumulators.h"
#include "Gaudi/Property.h"
#include "GaudiKernel/SmartIF.h"
#include "k4FWCore/Transformer.h"
#include "k4Interface/IGeoSvc.h"

#include "DD4hep/Detector.h"
#include "DDRec/MaterialManager.h"
#include "DDRec/SurfaceManager.h"

#include <Acts/Definitions/Units.hpp>
#include <Acts/EventData/BoundTrackParameters.hpp>
#include <Acts/EventData/ParticleHypothesis.hpp>
#include <Acts/EventData/SourceLink.hpp>
#include <Acts/EventData/TrackContainer.hpp>
#include <Acts/EventData/VectorMultiTrajectory.hpp>
#include <Acts/EventData/VectorTrackContainer.hpp>
#include <Acts/Geometry/GeometryContext.hpp>
#include <Acts/MagneticField/MagneticFieldContext.hpp>
#include <Acts/Material/HomogeneousSurfaceMaterial.hpp>
#include <Acts/Material/Material.hpp>
#include <Acts/Material/MaterialSlab.hpp>
#include <Acts/Propagator/DirectNavigator.hpp>
#include <Acts/Propagator/EigenStepper.hpp>
#include <Acts/Propagator/Propagator.hpp>
#include <Acts/Propagator/VoidNavigator.hpp>
#include <Acts/Surfaces/CylinderSurface.hpp>
#include <Acts/Surfaces/PerigeeSurface.hpp>
#include <Acts/Surfaces/PlaneSurface.hpp>
#include <Acts/Surfaces/StrawSurface.hpp>
#include <Acts/Surfaces/Surface.hpp>
#include <Acts/TrackFitting/GainMatrixSmoother.hpp>
#include <Acts/TrackFitting/GainMatrixUpdater.hpp>
#include <Acts/TrackFitting/KalmanFitter.hpp>
#include <Acts/Utilities/CalibrationContext.hpp>
#include <ActsPlugins/DD4hep/DD4hepFieldAdapter.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <tuple>
#include <vector>

namespace {

using namespace Acts::UnitLiterals;

using Trajectory = Acts::VectorMultiTrajectory;
using TrackContainer = Acts::TrackContainer<Acts::VectorTrackContainer, Acts::VectorMultiTrajectory, std::shared_ptr>;
using Stepper = Acts::EigenStepper<>;
using FitPropagator = Acts::Propagator<Stepper, Acts::DirectNavigator>;
using SinglePropagator = Acts::Propagator<Stepper, Acts::VoidNavigator>;
using KalmanFitter = Acts::KalmanFitter<FitPropagator, Trajectory>;

constexpr int kSiliconVolume = 1;
constexpr int kWireVolume = 2;
constexpr int kPassiveVolume = 3;

/// One measurement (or passive material layer) used in a fit
struct Measurement {
  std::shared_ptr<Acts::Surface> surface;
  bool isWire = false;
  bool isPassive = false;
  // silicon: local (u, v) on the plane; wire: signed drift radius and coordinate along the wire
  Acts::Vector2 value = Acts::Vector2::Zero();
  Acts::SquareMatrix2 covariance = Acts::SquareMatrix2::Identity();
  int dimension = 2;
  double driftRadius = 0.; // unsigned measured drift radius (wire only)
  int leftRight = 0;       // sign of the drift radius (wire only), 0 if not yet assigned
  double pathLength = 0.;  // along the track from the perigee, used for ordering
  edm4hep::TrackerHit hit = edm4hep::TrackerHit::makeEmpty();
};

struct MeasurementSourceLink {
  const Measurement* measurement;
};

template <typename track_state_proxy_t>
void calibrate(const Acts::GeometryContext&, const Acts::CalibrationContext&, const Acts::SourceLink& sourceLink,
               track_state_proxy_t trackState) {
  const Measurement& m = *sourceLink.get<MeasurementSourceLink>().measurement;
  trackState.setUncalibratedSourceLink(Acts::SourceLink{sourceLink});
  if (m.dimension == 1) {
    Acts::Vector<1> value;
    value << m.value[0];
    Acts::SquareMatrix<1> cov;
    cov << m.covariance(0, 0);
    trackState.allocateCalibrated(value, cov);
    trackState.setProjectorSubspaceIndices(std::array<Acts::BoundIndices, 1>{Acts::eBoundLoc0});
  } else {
    trackState.allocateCalibrated(m.value, m.covariance);
    trackState.setProjectorSubspaceIndices(std::array<Acts::BoundIndices, 2>{Acts::eBoundLoc0, Acts::eBoundLoc1});
  }
}

const Acts::Surface* surfaceOf(const Acts::SourceLink& sourceLink) {
  return sourceLink.get<MeasurementSourceLink>().measurement->surface.get();
}

Acts::Vector3 toActs(const edm4hep::Vector3d& v) { return {v.x, v.y, v.z}; }

/// Unit vector from (theta, phi) as stored in TrackerHitPlane::getU/getV
Acts::Vector3 fromThetaPhi(const edm4hep::Vector2f& tp) {
  return {std::sin(tp[0]) * std::cos(tp[1]), std::sin(tp[0]) * std::sin(tp[1]), std::cos(tp[0])};
}

/// Unit vector along the wire, see WireTrackerDigi_v01:
/// RotationZ(azimuthal angle) * RotationX(stereo angle) * e_z
Acts::Vector3 wireDirection(const edm4hep::SenseWireHit& hit) {
  const double a = hit.getWireStereoAngle(), phi = hit.getWireAzimuthalAngle();
  return {std::sin(a) * std::sin(phi), -std::sin(a) * std::cos(phi), std::cos(a)};
}

/// Carbon, used for the passive layers: only x/X0 matters for multiple scattering
Acts::Material carbon() {
  return Acts::Material::fromMassDensity(188.5_mm, 379.0_mm, 12.011, 6, 2.265 * Acts::UnitConstants::g / 1_cm3);
}

Acts::Material silicon() {
  return Acts::Material::fromMassDensity(93.7_mm, 465.2_mm, 28.0855, 14, 2.329 * Acts::UnitConstants::g / 1_cm3);
}

std::shared_ptr<const Acts::ISurfaceMaterial> slab(const Acts::Material& material, double xOverX0) {
  return std::make_shared<Acts::HomogeneousSurfaceMaterial>(Acts::MaterialSlab(material, xOverX0 * material.X0()));
}

} // namespace

using TrackColl = edm4hep::TrackCollection;
using WireHitColl = edm4hep::SenseWireHitCollection;
using SiHitColl = edm4hep::TrackerHitPlaneCollection;
using SiHitColls = std::vector<const SiHitColl*>;
using LikelihoodColl = podio::UserDataCollection<double>;

struct WireTrackExtension final : k4FWCore::MultiTransformer<std::tuple<TrackColl, TrackColl, LikelihoodColl>(
                                      const TrackColl&, const WireHitColl&, const SiHitColls&)> {
  WireTrackExtension(const std::string& name, ISvcLocator* svcLoc)
      : MultiTransformer(name, svcLoc,
                         {KeyValues("InputSiTracks", {"ConformalSiTracks"}),
                          KeyValues("InputWireHits", {"DCHTruthDigis"}),
                          KeyValues("InputSiHits", {"VTXBDigis", "VTXDDigis", "SiWrBDigis", "SiWrDDigis"})},
                         {KeyValues("OutputSiTracks", {"SiRefitTracks"}), KeyValues("OutputTracks", {"SiWireTracks"}),
                          // per SiWireTracks entry two values: sum over the measurements of ln det S and of
                          // r^T S^-1 r (r, S: predicted residual and its covariance in the forward filter);
                          // -2 ln L = chi2 + sum ln det S (likelihood-ratio tests of mass hypotheses)
                          KeyValues("OutputLikelihood", {"SiWireTracksLikelihood"})}) {}

  StatusCode initialize() override {
    if (auto sc = MultiTransformer::initialize(); sc.isFailure()) {
      return sc;
    }
    if (const auto& h = m_particleHypothesis.value();
        h != "muon" && h != "pion" && h != "kaon" && h != "proton" && h != "electron") {
      error() << "Unknown ParticleHypothesis " << h << endmsg;
      return StatusCode::FAILURE;
    }
    info() << "Particle hypothesis of the fits: " << m_particleHypothesis.value() << endmsg;
    m_geoSvc = serviceLocator()->service(m_geoSvcName);
    if (!m_geoSvc) {
      error() << "Unable to locate GeoSvc " << m_geoSvcName.value() << endmsg;
      return StatusCode::FAILURE;
    }
    dd4hep::Detector* detector = m_geoSvc->getDetector();

    auto field = std::make_shared<ActsPlugins::DD4hepFieldAdapter>(detector->field());
    m_bField = field;
    const auto actsLevel = static_cast<Acts::Logging::Level>(m_actsLogLevel.value());
    m_fitter = std::make_unique<KalmanFitter>(
        FitPropagator(Stepper(field), Acts::DirectNavigator(Acts::getDefaultLogger("DirectNavigator", actsLevel)),
                      Acts::getDefaultLogger("Propagator", actsLevel)),
        Acts::getDefaultLogger("KalmanFitter", actsLevel));
    m_propagator = std::make_unique<SinglePropagator>(Stepper(field), Acts::VoidNavigator());

    double pos[3] = {0., 0., 0.}, b[3] = {0., 0., 0.};
    detector->field().magneticField(pos, b);
    m_bz = b[2] / dd4hep::tesla;
    info() << "Bz at the origin: " << m_bz << " T" << endmsg;

    if (auto* surfaceManager = detector->extension<dd4hep::rec::SurfaceManager>(false)) {
      m_surfaceMap = surfaceManager->map("tracker");
    }
    if (m_surfaceMap == nullptr) {
      warning() << "No DD4hep tracker surface map, silicon material uses SiliconXOverX0" << endmsg;
    }

    if (m_passiveRadii.size() != m_passiveHalfLengths.size() || m_passiveRadii.size() != m_passiveXOverX0.size() ||
        m_bulkRadii.size() != m_bulkHalfLengths.size() || m_bulkRadii.size() != m_bulkXOverX0.size()) {
      error() << "Passive*/Bulk* radii, half lengths and x/X0 must have the same length" << endmsg;
      return StatusCode::FAILURE;
    }
    auto makeCylinders = [](const auto& radii, const auto& halfLengths, const auto& xOverX0, int firstLayer) {
      std::vector<std::shared_ptr<Acts::CylinderSurface>> cylinders;
      for (std::size_t i = 0; i < radii.size(); ++i) {
        auto cylinder =
            Acts::Surface::makeShared<Acts::CylinderSurface>(Acts::Transform3::Identity(), radii[i], halfLengths[i]);
        cylinder->assignSurfaceMaterial(slab(carbon(), xOverX0[i]));
        cylinder->assignGeometryId(Acts::GeometryIdentifier().withVolume(kPassiveVolume).withLayer(firstLayer + i));
        cylinders.push_back(cylinder);
      }
      return cylinders;
    };
    m_passiveCylinders =
        makeCylinders(m_passiveRadii.value(), m_passiveHalfLengths.value(), m_passiveXOverX0.value(), 1);
    m_bulkCylinders =
        makeCylinders(m_bulkRadii.value(), m_bulkHalfLengths.value(), m_bulkXOverX0.value(), m_passiveRadii.size() + 1);
    return StatusCode::SUCCESS;
  }

  StatusCode finalize() override {
    const auto n = [](const auto& c) { return static_cast<double>(c.nEntries()); };
    info() << "Silicon tracks: " << n(m_nSiTracks) << ", no IP state: " << n(m_nNoStart)
           << ", silicon refit failed: " << n(m_nSiFitFailed) << ", too few wire hits: " << n(m_nTooFewWireHits)
           << ", combined fit failed: " << n(m_nCombinedFitFailed) << ", extended: " << n(m_nExtended) << endmsg;
    if (m_recoverSilicon) {
      info() << "Recovered silicon hits: " << n(m_nSiRecovered) << " on " << n(m_nTracksSiRecovered) << " tracks"
             << endmsg;
    }
    if (m_nExtended.nEntries() > 0) {
      info() << "Wire hits per extended track: " << n(m_nWireHitsOnTrack) / n(m_nExtended) << endmsg;
    }
    if (m_nWithTruthSide.nEntries() > 0) {
      info() << "Correct left/right on track: " << n(m_nCorrectSide) / n(m_nWithTruthSide) << endmsg;
    }
    return MultiTransformer::finalize();
  }

  std::tuple<TrackColl, TrackColl, LikelihoodColl> operator()(const TrackColl& siTracks, const WireHitColl& wireHits,
                                                              const SiHitColls& siHitColls) const override {
    TrackColl siOut, combinedOut;
    LikelihoodColl likelihood;
    // candidates for the silicon-hit recovery: hits not used by any input track
    std::vector<edm4hep::TrackerHitPlane> siCandidates;
    if (m_recoverSilicon) {
      std::set<std::pair<std::uint32_t, int>> used;
      for (const auto& track : siTracks) {
        for (const auto& hit : track.getTrackerHits()) {
          used.emplace(hit.getObjectID().collectionID, hit.getObjectID().index);
        }
      }
      for (const auto* coll : siHitColls) {
        for (const auto& hit : *coll) {
          if (!used.count({hit.getObjectID().collectionID, hit.getObjectID().index})) {
            siCandidates.push_back(hit);
          }
        }
      }
    }
    for (const auto& siTrack : siTracks) {
      processTrack(siTrack, wireHits, siCandidates, siOut, combinedOut, likelihood);
    }
    return std::make_tuple(std::move(siOut), std::move(combinedOut), std::move(likelihood));
  }

private:
  // ---------------------------------------------------------------------------------------------
  void processTrack(const edm4hep::Track& siTrack, const WireHitColl& wireHits,
                    const std::vector<edm4hep::TrackerHitPlane>& siCandidates, TrackColl& siOut, TrackColl& combinedOut,
                    LikelihoodColl& likelihood) const {
    ++m_nSiTracks;
    const auto start = startParameters(siTrack);
    if (!start) {
      ++m_nNoStart;
      return;
    }

    // silicon measurements
    std::vector<Measurement> siMeasurements;
    for (const auto& hit : siTrack.getTrackerHits()) {
      if (!hit.isA<edm4hep::TrackerHitPlane>()) {
        continue;
      }
      siMeasurements.push_back(siliconMeasurement(hit.as<edm4hep::TrackerHitPlane>(), siMeasurements.size() + 1));
    }

    // 1. silicon-only refit
    std::vector<Measurement> measurements = siMeasurements;
    auto siFit = fit(*start, measurements, true);
    if (!siFit) {
      debug() << "Silicon refit failed" << endmsg;
      ++m_nSiFitFailed;
      return;
    }
    writeTrack(*siFit, measurements, siOut);
    // 2.-4. association of the wire hits and combined fit, iterated: after every combined fit all
    // wire hits are associated again with the improved track (hits are added and removed, the
    // left/right signs re-assigned) until the assignment no longer changes. The prediction for a
    // wire starts from the nearest smoothed track state inside it, so that it does not suffer from
    // the material missing in the single-surface propagation.
    auto wireMeasurements = sequentialAssociation(anchors(*siFit), wireHits);
    debug() << "Silicon track with " << siMeasurements.size() << " hits: " << wireMeasurements.size()
            << " wire hits associated" << endmsg;
    m_nAssociated += wireMeasurements.size();
    // the source links of a fit point into `measurements`, which therefore must stay unchanged
    // as long as the fit result is used
    std::optional<FitResult> combinedFit;
    auto wireLoop = [&]() {
      for (unsigned iteration = 0; iteration < m_maxIterations; ++iteration) {
        if (wireMeasurements.size() < m_minWireHits) {
          ++m_nTooFewWireHits;
          return false;
        }
        measurements = siMeasurements;
        measurements.insert(measurements.end(), wireMeasurements.begin(), wireMeasurements.end());
        combinedFit = fit(*start, measurements);
        if (!combinedFit) {
          debug() << "Combined fit failed in iteration " << iteration << endmsg;
          ++m_nCombinedFitFailed;
          return false;
        }
        auto reassociated = associateAll(anchors(*combinedFit), wireHits);
        debug() << "Iteration " << iteration << ": " << wireMeasurements.size() << " -> " << reassociated.size()
                << " wire hits" << endmsg;
        if (sameAssignment(reassociated, wireMeasurements)) {
          break;
        }
        wireMeasurements = std::move(reassociated);
      }
      return true;
    };
    if (!wireLoop()) {
      return;
    }
    // 5. silicon hits missed by the silicon pattern recognition
    std::size_t nRecovered = 0;
    for (unsigned round = 0; m_recoverSilicon && round < m_siliconRecoveryRounds; ++round) {
      auto recovered = recoverSilicon(anchors(*combinedFit), siCandidates, siMeasurements);
      if (recovered.empty()) {
        break;
      }
      debug() << "Round " << round << ": " << recovered.size() << " silicon hits recovered" << endmsg;
      nRecovered += recovered.size();
      for (auto& m : recovered) {
        m.surface->assignGeometryId(
            Acts::GeometryIdentifier().withVolume(kSiliconVolume).withSensitive(siMeasurements.size() + 1));
        siMeasurements.push_back(std::move(m));
      }
      // moving keeps the heap buffer, so the source links of previousFit stay valid
      const auto previousMeasurements = std::move(measurements);
      const auto previousFit = combinedFit;
      if (!wireLoop()) {
        // keep the result without the recovered hits
        writeExtended(*previousFit, previousMeasurements, combinedOut, siMeasurements.size() - recovered.size(),
                      likelihood);
        return;
      }
    }
    if (nRecovered > 0) {
      m_nSiRecovered += nRecovered;
      ++m_nTracksSiRecovered;
    }
    writeExtended(*combinedFit, measurements, combinedOut, siMeasurements.size(), likelihood);
  }

  // ---------------------------------------------------------------------------------------------
  /// Fit result: owns the track container and the measurements the source links point to
  struct FitResult {
    std::shared_ptr<TrackContainer> container;
    std::size_t trackIndex;
  };

  /// Smoothed track state with its transverse radius and path length from the perigee
  struct Anchor {
    double radius;
    double pathLength;
    Acts::BoundTrackParameters parameters;
  };

  /// Start parameters from the IP track state of the input track, with a loose covariance so that
  /// the fit result does not depend on the input fit
  Acts::ParticleHypothesis particleHypothesis() const {
    const std::string& name = m_particleHypothesis.value();
    if (name == "pion") {
      return Acts::ParticleHypothesis::pion();
    }
    if (name == "kaon") {
      return Acts::ParticleHypothesis::kaon();
    }
    if (name == "proton") {
      return Acts::ParticleHypothesis::proton();
    }
    if (name == "electron") {
      return Acts::ParticleHypothesis::electron();
    }
    return Acts::ParticleHypothesis::muon();
  }

  std::optional<Acts::BoundTrackParameters> startParameters(const edm4hep::Track& track) const {
    const auto states = track.getTrackStates();
    const auto ipState = std::find_if(states.begin(), states.end(),
                                      [](const auto& s) { return s.location == edm4hep::TrackState::AtIP; });
    if (ipState == states.end() || ipState->omega == 0.) {
      return std::nullopt;
    }
    const auto& s = *ipState;
    // LCIO convention (LC-DET-2006-004): point of closest approach = ref + (-d0 sin(phi), d0 cos(phi), z0);
    // sign(omega) = sign(charge) for Bz > 0
    const Acts::Vector3 ref(s.referencePoint.x, s.referencePoint.y, s.referencePoint.z);
    const Acts::Vector3 pca = ref + Acts::Vector3(-s.D0 * std::sin(s.phi), s.D0 * std::cos(s.phi), s.Z0);
    const double theta = std::atan2(1., s.tanLambda);
    const Acts::Vector3 dir(std::cos(s.phi) * std::sin(theta), std::sin(s.phi) * std::sin(theta), std::cos(theta));
    const double pT = 0.299792458e-3 * std::abs(m_bz) / std::abs(s.omega); // GeV, omega in 1/mm
    const double charge = (s.omega > 0 ? 1. : -1.) * (m_bz > 0 ? 1. : -1.);
    const double qOverP = charge / (pT / std::sin(theta)) / 1_GeV;

    Acts::BoundMatrix cov = Acts::BoundMatrix::Zero();
    cov(Acts::eBoundLoc0, Acts::eBoundLoc0) = std::pow(1_mm, 2);
    cov(Acts::eBoundLoc1, Acts::eBoundLoc1) = std::pow(1_mm, 2);
    cov(Acts::eBoundDir0, Acts::eBoundDir0) = std::pow(0.01, 2);
    cov(Acts::eBoundDir1, Acts::eBoundDir1) = std::pow(0.01, 2);
    cov(Acts::eBoundQOverP, Acts::eBoundQOverP) = std::pow(0.1 * qOverP, 2);
    cov(Acts::eBoundTime, Acts::eBoundTime) = std::pow(1_ns, 2);

    auto perigee = Acts::Surface::makeShared<Acts::PerigeeSurface>(Acts::Vector3::Zero());
    auto params = Acts::BoundTrackParameters::create(m_gctx, perigee, Acts::Vector4(pca.x(), pca.y(), pca.z(), 0.), dir,
                                                     qOverP, cov, particleHypothesis());
    if (!params.ok()) {
      return std::nullopt;
    }
    return *params;
  }

  Measurement siliconMeasurement(const edm4hep::TrackerHitPlane& hit, std::size_t index) const {
    const Acts::Vector3 u = fromThetaPhi(hit.getU()).normalized();
    const Acts::Vector3 v = (fromThetaPhi(hit.getV()) - fromThetaPhi(hit.getV()).dot(u) * u).normalized();
    Acts::Transform3 transform = Acts::Transform3::Identity();
    transform.linear().col(0) = u;
    transform.linear().col(1) = v;
    transform.linear().col(2) = u.cross(v);
    transform.translation() = toActs(hit.getPosition());

    Measurement m;
    m.surface = Acts::Surface::makeShared<Acts::PlaneSurface>(transform);
    m.surface->assignGeometryId(Acts::GeometryIdentifier().withVolume(kSiliconVolume).withSensitive(index));
    m.surface->assignSurfaceMaterial(slab(silicon(), siliconXOverX0(hit.getCellID())));
    m.dimension = 2;
    m.value = Acts::Vector2::Zero(); // the plane is centred on the hit
    m.covariance = Acts::SquareMatrix2::Zero();
    m.covariance(0, 0) = std::pow(hit.getDu(), 2);
    m.covariance(1, 1) = std::pow(hit.getDv(), 2);
    m.hit = hit;
    debug() << "Silicon hit at r = " << std::hypot(hit.getPosition().x, hit.getPosition().y)
            << " mm: x/X0 = " << siliconXOverX0(hit.getCellID()) << endmsg;
    return m;
  }

  double siliconXOverX0(std::uint64_t cellID) const {
    // explicit module material per subdetector (system ID in the lowest 5 bits of the cell ID)
    const auto system = static_cast<int>(cellID & 0x1f);
    for (std::size_t i = 0; i < m_moduleXOverX0Systems.size() && i < m_moduleXOverX0.size(); ++i) {
      if (m_moduleXOverX0Systems[i] == system) {
        return m_moduleXOverX0[i];
      }
    }
    if (m_surfaceMap != nullptr) {
      const auto it = m_surfaceMap->find(cellID & 0xffffffff); // volume ID, as in DDPlanarDigi
      if (it != m_surfaceMap->end()) {
        const auto* s = it->second;
        const double xOverX0 = s->innerThickness() / s->innerMaterial().radiationLength() +
                               s->outerThickness() / s->outerMaterial().radiationLength();
        // FIXME: for the vertex disks the lookup returns a surface without material (x/X0 ~ 1e-7)
        if (xOverX0 > 1e-5) {
          return xOverX0;
        }
      }
    }
    return m_siliconXOverX0;
  }

  /// Prediction of the track on the StrawSurface of a wire hit
  struct WirePrediction {
    Measurement measurement; // surface and hit filled, sign and value not yet
    Acts::BoundTrackParameters predicted;
    double pathLength;
    double alongWire; // coordinate of the measured position along the wire
  };

  std::optional<WirePrediction> predict(const Acts::BoundTrackParameters& track, const edm4hep::SenseWireHit& hit,
                                        std::size_t index) const {
    const Acts::Vector3 wirePoint = toActs(hit.getPosition());
    const Acts::Vector3 wireDir = wireDirection(hit);

    // cheap pre-selection with the circle of the track in the transverse plane
    if (!roughlyCompatible(track, wirePoint)) {
      return std::nullopt;
    }

    // surface centred on the wire at z = 0
    const double t0 = -wirePoint.z() / wireDir.z();
    const Acts::Vector3 centre = wirePoint + t0 * wireDir;
    Acts::Transform3 transform = Acts::Transform3::Identity();
    const Acts::Vector3 x = wireDir.unitOrthogonal();
    transform.linear().col(0) = x;
    transform.linear().col(1) = wireDir.cross(x);
    transform.linear().col(2) = wireDir;
    transform.translation() = centre;

    Measurement m;
    m.surface =
        Acts::Surface::makeShared<Acts::StrawSurface>(transform, m_strawRadius.value(), m_wireHalfLength.value());
    m.surface->assignGeometryId(Acts::GeometryIdentifier().withVolume(kWireVolume).withSensitive(index));
    m.isWire = true;
    m.hit = hit;
    m.driftRadius = hit.getDistanceToWire();
    m.dimension = m_useAlongWire ? 2 : 1;

    auto prediction = propagate(track, *m.surface);
    if (!prediction) {
      return std::nullopt;
    }
    // bulk material of the wire tracker (gas, wires, tube walls) on the wire surface, scaled with the
    // path length through the layer; line surfaces have no incidence correction in ACTS
    if (m_wireLayerXOverX0 > 0.) {
      const double sinTheta = std::max(prediction->first.direction().head<2>().norm(), 0.1);
      m.surface->assignSurfaceMaterial(slab(carbon(), m_wireLayerXOverX0 / sinTheta));
    }
    return WirePrediction{std::move(m), prediction->first, prediction->second, -t0};
  }

  /// Set the measured value: signed drift radius, or 0 +- r if the side is undecided (leftRight = 0)
  void setWireValue(Measurement& m, double alongWire) const {
    const double sigmaR = m.hit.as<edm4hep::SenseWireHit>().getDistanceToWireError();
    m.covariance = Acts::SquareMatrix2::Zero();
    m.covariance(0, 0) = sigmaR * sigmaR + (m.leftRight == 0 ? m.driftRadius * m.driftRadius : 0.);
    m.covariance(1, 1) = std::pow(m.hit.as<edm4hep::SenseWireHit>().getPositionAlongWireError(), 2);
    m.value = Acts::Vector2(m.leftRight * m.driftRadius, alongWire);
  }

  double associationChi2(const WirePrediction& p) const {
    const double dPred = p.predicted.parameters()[Acts::eBoundLoc0];
    const double varPred = (*p.predicted.covariance())(Acts::eBoundLoc0, Acts::eBoundLoc0);
    const double sigmaR = p.measurement.hit.as<edm4hep::SenseWireHit>().getDistanceToWireError();
    const double residual = std::abs(dPred) - p.measurement.driftRadius;
    return residual * residual / (varPred + sigmaR * sigmaR + std::pow(m_associationExtraSigma, 2));
  }

  /// Wire hit -> StrawSurface measurement, if compatible with the track; side from the prediction
  std::optional<Measurement> associate(const Acts::BoundTrackParameters& track, const edm4hep::SenseWireHit& hit,
                                       std::size_t index) const {
    auto p = predict(track, hit, index);
    if (!p || associationChi2(*p) > m_associationChi2Cut) {
      return std::nullopt;
    }
    Measurement& m = p->measurement;
    m.leftRight = p->predicted.parameters()[Acts::eBoundLoc0] >= 0 ? 1 : -1;
    if (m_useTruthLeftRight && hit.getType() != 0) {
      m.leftRight = hit.getType(); // diagnostics only, see SenseWireHitTruthSmearing
    }
    m.pathLength = p->pathLength;
    setWireValue(m, p->alongWire);
    return std::move(m);
  }

  /// Sequential Kalman filter outwards through the wire hits, starting from the outermost track
  /// state inside the wire tracker: every prediction spans about one cell, so the left/right
  /// decision is taken with a precise prediction that only uses hits further inside. If the
  /// prediction cannot resolve the side (|d| < AmbiguityNSigma sigma), the hit enters as 0 +- r.
  std::vector<Measurement> sequentialAssociation(const std::vector<Anchor>& anchors,
                                                 const WireHitColl& wireHits) const {
    std::vector<std::pair<double, edm4hep::SenseWireHit>> candidates;
    for (const auto& hit : wireHits) {
      candidates.emplace_back(std::hypot(hit.getPosition().x, hit.getPosition().y), hit);
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

    std::vector<Measurement> result;
    if (candidates.empty()) {
      return result;
    }
    const Anchor* start = &anchors.front();
    for (const auto& a : anchors) {
      if (a.radius < candidates.front().first - m_anchorGap) {
        start = &a;
      }
    }
    Acts::BoundTrackParameters state = start->parameters;
    double pathOffset = start->pathLength;
    const double p = state.absoluteMomentum() / 1_GeV;

    for (const auto& [radius, hit] : candidates) {
      auto pred = predict(state, hit, result.size() + 1);
      if (!pred) {
        continue;
      }
      // multiple scattering in the wire-tracker bulk along the step (Highland without log term)
      auto cov = *pred->predicted.covariance();
      const double theta = pred->predicted.parameters()[Acts::eBoundDir1];
      const double mass = state.particleHypothesis().mass() / 1_GeV;
      const double beta = p / std::hypot(p, mass);
      const double theta0sq = std::pow(0.0136 / (beta * p), 2) * pred->pathLength * m_bulkXOverX0PerMm;
      cov(Acts::eBoundDir1, Acts::eBoundDir1) += theta0sq;
      cov(Acts::eBoundDir0, Acts::eBoundDir0) += theta0sq / std::pow(std::sin(theta), 2);
      Acts::BoundTrackParameters predicted(pred->predicted.referenceSurface().getSharedPtr(),
                                           pred->predicted.parameters(), cov, state.particleHypothesis());
      pred->predicted = predicted;
      if (associationChi2(*pred) > m_associationChi2Cut) {
        continue;
      }

      Measurement& m = pred->measurement;
      const double dPred = predicted.parameters()[Acts::eBoundLoc0];
      const double sigmaPred = std::sqrt(cov(Acts::eBoundLoc0, Acts::eBoundLoc0));
      m.leftRight = std::abs(dPred) < m_ambiguityNSigma * sigmaPred ? 0 : (dPred >= 0 ? 1 : -1);
      if (m_useTruthLeftRight && hit.getType() != 0) {
        m.leftRight = hit.getType();
      }
      m.pathLength = pathOffset + pred->pathLength;
      setWireValue(m, pred->alongWire);

      // Kalman update with the drift radius (loc0)
      const double r = m.value[0] - dPred;
      const double s = cov(Acts::eBoundLoc0, Acts::eBoundLoc0) + m.covariance(0, 0);
      const Acts::BoundVector gain = cov.col(Acts::eBoundLoc0) / s;
      Acts::BoundVector updated = predicted.parameters() + gain * r;
      Acts::BoundMatrix updatedCov = cov - gain * cov.row(Acts::eBoundLoc0);
      state = Acts::BoundTrackParameters(m.surface, updated, updatedCov, state.particleHypothesis());
      pathOffset = m.pathLength;
      result.push_back(std::move(m));
    }

    // undecided sides: take them from a fit of all hits (prediction of the smoothed track) later
    for (auto& m : result) {
      if (m.leftRight == 0) {
        m.leftRight = 1; // placeholder sign, value stays 0 +- r until re-association
        m.value[0] = 0.;
      }
    }
    return result;
  }

  /// Transverse-plane pre-selection: circle of the track vs. the wire position at the track's z
  bool roughlyCompatible(const Acts::BoundTrackParameters& track, const Acts::Vector3& wirePoint) const {
    const Acts::Vector3 pos = track.position(m_gctx);
    const Acts::Vector3 dir = track.direction();
    const double pT = track.transverseMomentum() / 1_GeV;
    const double radius = pT / (0.299792458e-3 * std::abs(m_bz)); // mm
    const double charge = track.charge();
    // centre of the circle: rotate the transverse direction by -90 deg for positive charge in Bz > 0
    const Acts::Vector2 t = Acts::Vector2(dir.x(), dir.y()).normalized();
    const double s = (charge * m_bz > 0) ? -1. : 1.;
    const Acts::Vector2 centre = Acts::Vector2(pos.x(), pos.y()) + s * radius * Acts::Vector2(-t.y(), t.x());
    const double rho = Acts::Vector2(wirePoint.x() - centre.x(), wirePoint.y() - centre.y()).norm();
    return std::abs(rho - radius) < m_roadWidth;
  }

  std::optional<std::pair<Acts::BoundTrackParameters, double>> propagate(const Acts::BoundTrackParameters& start,
                                                                         const Acts::Surface& target) const {
    SinglePropagator::Options<> options(m_gctx, m_mctx);
    options.pathLimit = 10_m;
    auto result = m_propagator->propagate(start, target, options);
    if (!result.ok() || !result->endParameters || !result->endParameters->covariance()) {
      return std::nullopt;
    }
    return std::make_pair(*result->endParameters, result->pathLength);
  }

  /// Kalman fit through the given measurements and the passive cylinders, ordered along the track
  std::optional<FitResult> fit(const Acts::BoundTrackParameters& start, std::vector<Measurement>& measurements,
                               bool withBulkCylinders = false) const {
    // path lengths of the silicon planes (the wire ones are known from the association)
    for (auto& m : measurements) {
      if (!m.isWire) {
        const auto p = propagate(start, *m.surface);
        m.pathLength = p ? p->second : std::numeric_limits<double>::max();
      }
    }
    std::sort(measurements.begin(), measurements.end(),
              [](const Measurement& a, const Measurement& b) { return a.pathLength < b.pathLength; });

    // surface sequence: measurements plus the passive cylinders the track crosses before the last measurement
    std::vector<std::pair<double, const Acts::Surface*>> sequence;
    for (const auto& m : measurements) {
      sequence.emplace_back(m.pathLength, m.surface.get());
    }
    const double lastPath = measurements.empty() ? 0. : measurements.back().pathLength;
    auto addCylinders = [&](const auto& cylinders) {
      for (const auto& cylinder : cylinders) {
        const auto p = propagate(start, *cylinder);
        if (p && p->second < lastPath) {
          sequence.emplace_back(p->second, cylinder.get());
        }
      }
    };
    addCylinders(m_passiveCylinders);
    if (withBulkCylinders) {
      addCylinders(m_bulkCylinders); // wire-tracker bulk, which in the combined fit is on the wires
    }
    std::sort(sequence.begin(), sequence.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<const Acts::Surface*> surfaces;
    for (const auto& [path, surface] : sequence) {
      surfaces.push_back(surface);
    }
    if (msgLevel(MSG::VERBOSE)) {
      for (const auto& m : measurements) {
        const auto pos = m.hit.getPosition();
        verbose() << "  " << m.surface->geometryId() << " path " << m.pathLength << " r " << std::hypot(pos.x, pos.y)
                  << " z " << pos.z << " side " << m.leftRight << endmsg;
      }
    }

    std::vector<Acts::SourceLink> sourceLinks;
    for (const auto& m : measurements) {
      sourceLinks.emplace_back(MeasurementSourceLink{&m});
    }

    Acts::KalmanFitterExtensions<Trajectory> extensions;
    extensions.calibrator.connect<&calibrate<Trajectory::TrackStateProxy>>();
    extensions.updater.connect<&Acts::GainMatrixUpdater::operator()<Trajectory>>(&m_updater);
    extensions.smoother.connect<&Acts::GainMatrixSmoother::operator()<Trajectory>>(&m_smoother);
    extensions.surfaceAccessor.connect<&surfaceOf>();

    Acts::PropagatorPlainOptions propagatorOptions(m_gctx, m_mctx);
    propagatorOptions.pathLimit = 10_m;
    Acts::KalmanFitterOptions<Trajectory> options(m_gctx, m_mctx, m_cctx, extensions, propagatorOptions,
                                                  &start.referenceSurface(), m_multipleScattering, m_energyLoss);
    // the perigee is always in front of the first measurement
    options.referenceSurfaceStrategy = Acts::TrackExtrapolationStrategy::first;

    auto container = std::make_shared<TrackContainer>(std::make_shared<Acts::VectorTrackContainer>(),
                                                      std::make_shared<Acts::VectorMultiTrajectory>());
    auto result = m_fitter->fit(sourceLinks.begin(), sourceLinks.end(), start, options, surfaces, *container);
    if (!result.ok()) {
      debug() << "Kalman fit failed: " << result.error().message() << endmsg;
      return std::nullopt;
    }
    if (!result->hasReferenceSurface()) {
      debug() << "Kalman fit could not be expressed at the perigee" << endmsg;
      return std::nullopt;
    }
    return FitResult{container, result->index()};
  }

  Acts::BoundTrackParameters perigeeParameters(const FitResult& fit) const {
    const auto track = fit.container->getTrack(fit.trackIndex);
    return Acts::BoundTrackParameters(track.referenceSurface().getSharedPtr(), track.parameters(), track.covariance(),
                                      track.particleHypothesis());
  }

  /// Perigee and smoothed measurement states of a fit, ordered in radius
  std::vector<Anchor> anchors(const FitResult& fit) const {
    std::vector<Anchor> result{{0., 0., perigeeParameters(fit)}};
    const auto track = fit.container->getTrack(fit.trackIndex);
    for (const auto& ts : track.trackStatesReversed()) {
      if (!ts.hasSmoothed() || !ts.typeFlags().test(Acts::TrackStateFlag::HasMeasurement)) {
        continue;
      }
      const auto& m = *ts.getUncalibratedSourceLink().template get<MeasurementSourceLink>().measurement;
      Acts::BoundTrackParameters params(ts.referenceSurface().getSharedPtr(), ts.smoothed(), ts.smoothedCovariance(),
                                        track.particleHypothesis());
      result.push_back({params.position(m_gctx).head<2>().norm(), m.pathLength, params});
    }
    std::sort(result.begin(), result.end(), [](const Anchor& a, const Anchor& b) { return a.radius < b.radius; });
    return result;
  }

  std::vector<Measurement> associateAll(const std::vector<Anchor>& anchors, const WireHitColl& wireHits) const {
    std::vector<Measurement> result;
    for (const auto& wireHit : wireHits) {
      // innermost-first: the last anchor at least AnchorGap inside the wire
      const double radius = std::hypot(wireHit.getPosition().x, wireHit.getPosition().y);
      const Anchor* anchor = &anchors.front();
      for (const auto& a : anchors) {
        if (a.radius < radius - m_anchorGap) {
          anchor = &a;
        }
      }
      if (auto m = associate(anchor->parameters, wireHit, result.size() + 1)) {
        m->pathLength += anchor->pathLength;
        result.push_back(std::move(*m));
      }
    }
    return result;
  }

  void writeExtended(const auto& combinedFit, const std::vector<Measurement>& measurements, TrackColl& combinedOut,
                     std::size_t nSilicon, LikelihoodColl& likelihood) const {
    ++m_nExtended;
    m_nWireHitsOnTrack += measurements.size() - nSilicon;
    for (const auto& m : measurements) {
      if (m.isWire && m.hit.getType() != 0) {
        ++m_nWithTruthSide;
        if (m.leftRight == m.hit.getType()) {
          ++m_nCorrectSide;
        }
      }
    }
    writeTrack(combinedFit, measurements, combinedOut);
    const auto [logDet, chi2] = predictionLikelihood(combinedFit);
    likelihood.push_back(logDet);
    likelihood.push_back(chi2);
  }

  /// Sums over the measurements of ln det S and r^T S^-1 r with the predicted residual r and its
  /// covariance S = H P_pred H^T + V of the forward filter (prediction-error decomposition of the
  /// likelihood)
  std::pair<double, double> predictionLikelihood(const FitResult& fit) const {
    const auto track = fit.container->getTrack(fit.trackIndex);
    double logDet = 0., chi2 = 0.;
    for (const auto& ts : track.trackStatesReversed()) {
      if (!ts.typeFlags().test(Acts::TrackStateFlag::HasMeasurement) ||
          ts.typeFlags().test(Acts::TrackStateFlag::IsOutlier) || !ts.hasPredicted()) {
        continue;
      }
      const auto& m = *ts.getUncalibratedSourceLink().template get<MeasurementSourceLink>().measurement;
      const auto pred = ts.predicted();
      const auto predCov = ts.predictedCovariance();
      if (m.dimension == 1) {
        const double S = predCov(Acts::eBoundLoc0, Acts::eBoundLoc0) + m.covariance(0, 0);
        const double r = m.value[0] - pred[Acts::eBoundLoc0];
        logDet += std::log(S);
        chi2 += r * r / S;
      } else {
        const Acts::SquareMatrix2 S = predCov.template topLeftCorner<2, 2>() + m.covariance;
        const Acts::Vector2 r = m.value - pred.template head<2>();
        logDet += std::log(S.determinant());
        chi2 += r.dot(S.inverse() * r);
      }
    }
    return {logDet, chi2};
  }

  /// Silicon hits compatible with the track that are not yet on it: prediction on the plane of the
  /// hit from the nearest smoothed state inside it, 2D chi2 with prediction + hit covariance; at
  /// most one hit (the best) per sensor
  std::vector<Measurement> recoverSilicon(const std::vector<Anchor>& anchors,
                                          const std::vector<edm4hep::TrackerHitPlane>& candidates,
                                          const std::vector<Measurement>& onTrack) const {
    // layers that already have a hit on the track: a candidate of the same system whose distance to
    // a track hit along the sensor normal (radial in the barrel, z in the disks) is below
    // SiliconLayerGap is in an occupied layer. A second hit in the same layer (split cluster, sensor
    // overlap) is not wanted, and two nearly coincident planes disturb the DirectNavigator.
    auto layerOccupied = [&](const edm4hep::TrackerHitPlane& hit) {
      const int system = static_cast<int>(hit.getCellID() & 0x1f);
      const Acts::Vector3 normal = fromThetaPhi(hit.getU()).cross(fromThetaPhi(hit.getV())).normalized();
      return std::any_of(onTrack.begin(), onTrack.end(), [&](const Measurement& m) {
        return static_cast<int>(m.hit.getCellID() & 0x1f) == system &&
               std::abs((toActs(m.hit.getPosition()) - toActs(hit.getPosition())).dot(normal)) < m_siliconLayerGap;
      });
    };
    const auto& perigee = anchors.front().parameters;
    const double cotTheta = 1. / std::tan(perigee.parameters()[Acts::eBoundDir1]);
    const double z0 = perigee.position(m_gctx).z();

    std::map<std::uint64_t, std::pair<double, Measurement>> best; // sensor -> (chi2, measurement)
    for (const auto& hit : candidates) {
      const Acts::Vector3 pos = toActs(hit.getPosition());
      const double radius = pos.head<2>().norm();
      if (layerOccupied(hit)) {
        continue;
      }
      // cheap pre-selection: road around the track circle and the straight line in (r, z)
      if (!roughlyCompatible(perigee, pos) || std::abs(pos.z() - (z0 + radius * cotTheta)) > m_roadWidth) {
        continue;
      }
      const Anchor* anchor = &anchors.front();
      for (const auto& a : anchors) {
        if (a.radius < radius - m_anchorGap) {
          anchor = &a;
        }
      }
      Measurement m = siliconMeasurement(hit, 0);
      auto prediction = propagate(anchor->parameters, *m.surface);
      if (!prediction) {
        continue;
      }
      const Acts::Vector2 residual = -prediction->first.parameters().head<2>();
      Acts::SquareMatrix2 cov = prediction->first.covariance()->topLeftCorner<2, 2>() + m.covariance;
      cov += std::pow(m_siliconExtraSigma.value(), 2) * Acts::SquareMatrix2::Identity();
      const double chi2 = residual.dot(cov.inverse() * residual);
      verbose() << "Silicon candidate at r = " << radius << " z = " << pos.z() << ": residual (" << residual[0] << ", "
                << residual[1] << ") mm, chi2 = " << chi2 << endmsg;
      if (chi2 > m_siliconChi2Cut) {
        continue;
      }
      const std::uint64_t sensor = hit.getCellID() & 0xffffffff;
      auto it = best.find(sensor);
      if (it == best.end() || chi2 < it->second.first) {
        best.insert_or_assign(sensor, std::make_pair(chi2, std::move(m)));
      }
    }
    std::vector<Measurement> result;
    for (auto& [sensor, entry] : best) {
      debug() << "Recovered silicon hit at r = "
              << std::hypot(entry.second.hit.getPosition().x, entry.second.hit.getPosition().y)
              << " mm, chi2 = " << entry.first << endmsg;
      result.push_back(std::move(entry.second));
    }
    return result;
  }

  /// Same wire hits with the same left/right signs
  static bool sameAssignment(const std::vector<Measurement>& a, const std::vector<Measurement>& b) {
    auto key = [](const std::vector<Measurement>& v) {
      std::vector<std::pair<int, int>> k;
      for (const auto& m : v) {
        k.emplace_back(m.hit.getObjectID().index, m.leftRight);
      }
      std::sort(k.begin(), k.end());
      return k;
    };
    return key(a) == key(b);
  }

  // ---------------------------------------------------------------------------------------------
  void writeTrack(const FitResult& fit, const std::vector<Measurement>& /*measurements*/, TrackColl& out) const {
    const auto track = fit.container->getTrack(fit.trackIndex);
    auto edmTrack = out.create();
    edmTrack.setChi2(track.chi2());
    edmTrack.setNdf(track.nDoF());
    edmTrack.setType(0);

    std::optional<Acts::BoundTrackParameters> first, last;
    for (const auto& ts : track.trackStatesReversed()) {
      if (!ts.typeFlags().test(Acts::TrackStateFlag::HasMeasurement) || !ts.hasSmoothed()) {
        continue;
      }
      const auto& m = *ts.getUncalibratedSourceLink().template get<MeasurementSourceLink>().measurement;
      edmTrack.addToTrackerHits(m.hit);
      Acts::BoundTrackParameters params(ts.referenceSurface().getSharedPtr(), ts.smoothed(), ts.smoothedCovariance(),
                                        track.particleHypothesis());
      if (!last) {
        last = params;
      }
      first = params;
    }
    edmTrack.addToTrackStates(toEdm(perigeeParameters(fit), edm4hep::TrackState::AtIP));
    if (first) {
      edmTrack.addToTrackStates(toEdm(*first, edm4hep::TrackState::AtFirstHit));
      edmTrack.addToTrackStates(toEdm(*last, edm4hep::TrackState::AtLastHit));
    }
  }

  /// ACTS bound parameters -> edm4hep (LCIO) track state with the reference point at the global
  /// position of the parameters; the covariance is transformed with the Jacobian of
  /// (d0, z0, phi, theta, q/p) -> (d0, phi, omega, z0, tanLambda), d0 sign fixed numerically.
  edm4hep::TrackState toEdm(const Acts::BoundTrackParameters& params, int location) const {
    edm4hep::TrackState state;
    state.location = location;
    const auto& p = params.parameters();
    const double phi = p[Acts::eBoundDir0], theta = p[Acts::eBoundDir1], qOverP = p[Acts::eBoundQOverP] * 1_GeV;
    const double c = 0.299792458e-3 * m_bz; // omega = c * (q/p) / sin(theta)

    // perigee parameters w.r.t. the origin for AtIP, reference point = parameter position otherwise
    Acts::Vector3 ref = Acts::Vector3::Zero();
    double d0 = 0., z0 = 0., d0Sign = 1.;
    if (location == edm4hep::TrackState::AtIP) {
      const Acts::Vector3 pca = params.position(m_gctx);
      d0 = -pca.x() * std::sin(phi) + pca.y() * std::cos(phi);
      z0 = pca.z();
      if (std::abs(p[Acts::eBoundLoc0]) > 1e-9) {
        d0Sign = d0 * p[Acts::eBoundLoc0] > 0 ? 1. : -1.;
      }
    } else {
      ref = params.position(m_gctx);
    }
    state.D0 = d0;
    state.Z0 = z0;
    state.phi = phi;
    state.tanLambda = 1. / std::tan(theta);
    state.omega = c * qOverP / std::sin(theta);
    state.referencePoint = edm4hep::Vector3f(ref.x(), ref.y(), ref.z());

    if (params.covariance()) {
      // rows: edm4hep d0, phi, omega, z0, tanLambda; columns: ACTS loc0, loc1, phi, theta, q/p
      Acts::Matrix<5, 5> J = Acts::Matrix<5, 5>::Zero();
      J(0, 0) = d0Sign;
      J(1, 2) = 1.;
      J(2, 3) = -c * qOverP * std::cos(theta) / std::pow(std::sin(theta), 2);
      J(2, 4) = c / std::sin(theta) * 1_GeV;
      J(3, 1) = 1.;
      J(4, 3) = -1. / std::pow(std::sin(theta), 2);
      const Acts::SquareMatrix<5> cov = J * params.covariance()->topLeftCorner<5, 5>() * J.transpose();
      using P = edm4hep::TrackParams;
      const P idx[5] = {P::d0, P::phi, P::omega, P::z0, P::tanLambda};
      for (int i = 0; i < 5; ++i) {
        for (int j = 0; j <= i; ++j) {
          state.setCovMatrix(cov(i, j), idx[i], idx[j]);
        }
      }
    }
    return state;
  }

  // ---------------------------------------------------------------------------------------------
  Gaudi::Property<std::string> m_geoSvcName{this, "GeoSvcName", "GeoSvc", "Geometry service"};
  Gaudi::Property<double> m_associationChi2Cut{this, "AssociationChi2Cut", 25., "chi2 cut for a wire hit on the track"};
  Gaudi::Property<double> m_associationExtraSigma{
      this, "AssociationExtraSigma_mm", 0.3,
      "Uncertainty added to the prediction for the association (material not on the propagation path) [mm]"};
  Gaudi::Property<double> m_anchorGap{this, "AnchorGap_mm", 5.,
                                      "Minimum radial distance between the starting track state and a wire [mm]"};
  Gaudi::Property<double> m_ambiguityNSigma{this, "AmbiguityNSigma", 2.,
                                            "Side undecided if |d_pred| < AmbiguityNSigma * sigma(d_pred)"};
  Gaudi::Property<double> m_bulkXOverX0PerMm{this, "BulkXOverX0PerMm", 1.5e-6,
                                             "x/X0 per mm of the wire-tracker bulk for the sequential filter"};
  Gaudi::Property<double> m_wireLayerXOverX0{this, "WireLayerXOverX0", 0.,
                                             "Bulk x/X0 of the wire tracker per measured layer at normal incidence"};
  Gaudi::Property<double> m_roadWidth{this, "RoadWidth_mm", 50., "Pre-selection road in the transverse plane [mm]"};
  Gaudi::Property<double> m_strawRadius{this, "StrawRadius_mm", 25., "Bound of the straw surfaces [mm]"};
  Gaudi::Property<double> m_wireHalfLength{this, "WireHalfLength_mm", 3000.,
                                           "Bound of the straw surfaces along the wire [mm] (ALLEGRO: |z| < 2750 mm)"};
  Gaudi::Property<bool> m_useTruthLeftRight{this, "UseTruthLeftRight", false,
                                            "Diagnostics: take left/right from SenseWireHit::type (truth digis)"};
  Gaudi::Property<bool> m_useAlongWire{this, "UseAlongWireCoordinate", false,
                                       "Use the coordinate along the wire (2D wire measurements)"};
  Gaudi::Property<unsigned> m_minWireHits{this, "MinWireHits", 5, "Minimum number of associated wire hits"};
  Gaudi::Property<unsigned> m_maxIterations{this, "MaxIterations", 8, "Maximum number of combined fits"};
  Gaudi::Property<bool> m_recoverSilicon{this, "RecoverSiliconHits", false,
                                         "Search for silicon hits missed by the silicon pattern recognition"};
  Gaudi::Property<unsigned> m_siliconRecoveryRounds{this, "SiliconRecoveryRounds", 2,
                                                    "Maximum number of silicon-recovery rounds (each with refit)"};
  Gaudi::Property<double> m_siliconLayerGap{
      this, "SiliconLayerGap_mm", 5.,
      "A candidate is in an occupied layer if a track hit of the same system is closer along the sensor normal [mm]"};
  Gaudi::Property<double> m_siliconChi2Cut{this, "SiliconChi2Cut", 16., "2D chi2 cut for a recovered silicon hit"};
  Gaudi::Property<double> m_siliconExtraSigma{
      this, "SiliconExtraSigma_mm", 0.01,
      "Uncertainty added to the silicon prediction (material not on the propagation path) [mm]"};
  Gaudi::Property<int> m_actsLogLevel{this, "ActsLogLevel", 3,
                                      "ACTS log level of the fitter (0 = VERBOSE ... 3 = WARNING)"};
  Gaudi::Property<std::string> m_particleHypothesis{this, "ParticleHypothesis", "muon",
                                                    "Mass hypothesis of the fits: muon, pion, kaon, proton, electron"};
  Gaudi::Property<bool> m_multipleScattering{this, "MultipleScattering", true, ""};
  Gaudi::Property<bool> m_energyLoss{this, "EnergyLoss", true, ""};
  Gaudi::Property<std::vector<int>> m_moduleXOverX0Systems{
      this,
      "ModuleXOverX0Systems",
      {},
      "System IDs whose measurement planes get ModuleXOverX0 instead of the DD4hep value"};
  Gaudi::Property<std::vector<double>> m_moduleXOverX0{this, "ModuleXOverX0", {}, "x/X0 of one module side"};
  Gaudi::Property<double> m_siliconXOverX0{this, "SiliconXOverX0", 0.001,
                                           "x/X0 of a silicon layer if not found in the DD4hep surfaces"};
  Gaudi::Property<std::vector<double>> m_passiveRadii{
      this, "PassiveRadii", {}, "Passive material cylinders: radii [mm]"};
  Gaudi::Property<std::vector<double>> m_passiveHalfLengths{this, "PassiveHalfLengths", {}, "half lengths [mm]"};
  Gaudi::Property<std::vector<double>> m_passiveXOverX0{this, "PassiveXOverX0", {}, "x/X0 at normal incidence"};
  Gaudi::Property<std::vector<double>> m_bulkRadii{
      this, "BulkRadii", {}, "Wire-tracker bulk as cylinders for the silicon-only fit: radii [mm]"};
  Gaudi::Property<std::vector<double>> m_bulkHalfLengths{this, "BulkHalfLengths", {}, "half lengths [mm]"};
  Gaudi::Property<std::vector<double>> m_bulkXOverX0{this, "BulkXOverX0", {}, "x/X0 at normal incidence"};

  mutable Gaudi::Accumulators::Counter<> m_nSiTracks{this, "Input silicon tracks"};
  mutable Gaudi::Accumulators::Counter<> m_nNoStart{this, "No IP track state"};
  mutable Gaudi::Accumulators::Counter<> m_nSiFitFailed{this, "Silicon refit failed"};
  mutable Gaudi::Accumulators::Counter<> m_nTooFewWireHits{this, "Too few wire hits"};
  mutable Gaudi::Accumulators::Counter<> m_nCombinedFitFailed{this, "Combined fit failed"};
  mutable Gaudi::Accumulators::Counter<> m_nExtended{this, "Extended tracks"};
  mutable Gaudi::Accumulators::Counter<> m_nAssociated{this, "Associated wire hits"};
  mutable Gaudi::Accumulators::Counter<> m_nWireHitsOnTrack{this, "Wire hits on extended tracks"};
  mutable Gaudi::Accumulators::Counter<> m_nWithTruthSide{this, "Wire hits on track with true left/right"};
  mutable Gaudi::Accumulators::Counter<> m_nCorrectSide{this, "Wire hits on track with correct left/right"};
  mutable Gaudi::Accumulators::Counter<> m_nSiRecovered{this, "Recovered silicon hits"};
  mutable Gaudi::Accumulators::Counter<> m_nTracksSiRecovered{this, "Tracks with recovered silicon hits"};

  SmartIF<IGeoSvc> m_geoSvc;
  std::shared_ptr<const Acts::MagneticFieldProvider> m_bField;
  std::unique_ptr<KalmanFitter> m_fitter;
  std::unique_ptr<SinglePropagator> m_propagator;
  Acts::GainMatrixUpdater m_updater;
  Acts::GainMatrixSmoother m_smoother;
  const dd4hep::rec::SurfaceMap* m_surfaceMap = nullptr;
  std::vector<std::shared_ptr<Acts::CylinderSurface>> m_passiveCylinders;
  std::vector<std::shared_ptr<Acts::CylinderSurface>> m_bulkCylinders;
  double m_bz = 0.;

  Acts::GeometryContext m_gctx = Acts::GeometryContext::dangerouslyDefaultConstruct();
  Acts::MagneticFieldContext m_mctx;
  Acts::CalibrationContext m_cctx;
};

DECLARE_COMPONENT(WireTrackExtension)
