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
#pragma once

// k4ActsTracking
#include "k4ActsTracking/CKFTracking.hxx"
#include "k4ActsTracking/Helpers.hxx"
#include "k4ActsTracking/IActsGeoSvc.h"
#include "k4ActsTracking/Measurement.hxx"
#include "k4ActsTracking/MeasurementCalibrator.hxx"
#include "k4ActsTracking/RunnerCommon.hxx"
#include "k4ActsTracking/SelectingTrackStateCreator.hxx"
#include "k4ActsTracking/SourceLink.hxx"

// edm4hep
#include <edm4hep/MutableTrack.h>
#include <edm4hep/TrackCollection.h>
#include <edm4hep/TrackState.h>
#include <edm4hep/TrackerHit.h>
#include <edm4hep/TrackerHitPlaneCollection.h>
#include <edm4hep/Vector3f.h>

// podio
#include <podio/ObjectID.h>

// ACTS
#include <Acts/Definitions/Units.hpp>
#include <Acts/EventData/BoundTrackParameters.hpp>
#include <Acts/EventData/ParticleHypothesis.hpp>
#include <Acts/EventData/TrackStateType.hpp>
#include <Acts/EventData/VectorMultiTrajectory.hpp>
#include <Acts/EventData/VectorTrackContainer.hpp>
#include <Acts/Geometry/GeometryContext.hpp>
#include <Acts/Geometry/TrackingGeometry.hpp>
#include <Acts/MagneticField/MagneticFieldContext.hpp>
#include <Acts/MagneticField/MagneticFieldProvider.hpp>
#include <Acts/Propagator/ActorList.hpp>
#include <Acts/Propagator/DefaultActor.hpp>
#include <Acts/Propagator/EigenStepper.hpp>
#include <Acts/Propagator/MaterialInteractor.hpp>
#include <Acts/Propagator/Navigator.hpp>
#include <Acts/Propagator/Propagator.hpp>
#include <Acts/Seeding/EstimateTrackParamsFromSeed.hpp>
#include <Acts/Surfaces/PerigeeSurface.hpp>
#include <Acts/Surfaces/Surface.hpp>
#include <Acts/TrackFinding/CombinatorialKalmanFilter.hpp>
#include <Acts/TrackFinding/TrackSelector.hpp>
#include <Acts/TrackFitting/GainMatrixUpdater.hpp>
#include <Acts/Utilities/TrackHelpers.hpp>

// ActsPlugins: centralised ACTS -> EDM4hep conversion
#include <ActsPlugins/EDM4hep/EDM4hepUtil.hpp>

// TBB
#include <tbb/parallel_sort.h>
#include <tbb/task_arena.h>

#include <fmt/format.h>

// Standard
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ACTSTracking {

/// CKF-specific type aliases (shared runner types live in RunnerCommon.hxx).
using CKFTrackFinderOptions = Acts::CombinatorialKalmanFilterOptions<CKFTrackContainer>;
using CombKalmanFilter = Acts::CombinatorialKalmanFilter<CKFPropagator, CKFTrackContainer>;

/**
 * @brief Convert estimated seed parameters into an edm4hep seed TrackState.
 *
 * @param location AtFirstHit for seeds at the bottom (inner) SP; AtLastHit for
 *                 outside-in seeds, whose parameters are at the top (outer) SP.
 */
template <class Alg>
edm4hep::TrackState makeSeedTrackState(const Alg& /*alg*/, const IActsGeoSvc& geo, const Acts::GeometryContext& geoCtx,
                                       const Acts::BoundTrackParameters& paramseed,
                                       Acts::MagneticFieldProvider::Cache& magCache,
                                       edm4hep::TrackState::Location location = edm4hep::TrackState::AtFirstHit) {
  // The centralised converter re-expresses the seed parameters at an ad-hoc
  // perigee and evaluates the local field at their position itself.
  return ActsPlugins::EDM4hepUtil::writeTrackState(geoCtx, location, paramseed, *geo.magneticField(), magCache);
}

/**
 * @brief Append a seed track (its tracker hits + seed track state) to @p seedCollection.
 *
 * Centralises the locked create/add pattern shared by the seeding algorithms:
 * the lock serialises the podio collection mutation, then a new track is created
 * with the given hits and seed track state. @p trackerHits is any range of
 * edm4hep::TrackerHit - e.g. a std::array for a fixed triplet seed, or a
 * transformed view for a variable-size candidate.
 */
template <class HitRange>
void appendSeedTrack(edm4hep::TrackCollection& seedCollection, std::mutex& seedMutex,
                     const edm4hep::TrackState& seedTrackState, const HitRange& trackerHits) {
  std::lock_guard<std::mutex> lock(seedMutex);
  auto seedTrack = seedCollection.create();
  for (const auto& hit : trackerHits) {
    seedTrack.addToTrackerHits(hit);
  }
  seedTrack.addToTrackStates(seedTrackState);
}

/// A triplet seed track not yet written out: its seed track state and hits.
struct PendingSeedTrack {
  edm4hep::TrackState state;
  std::array<edm4hep::TrackerHit, 3> hits;
};

/**
 * @brief Append @p seedTracks to @p seedCollection, leaving out those flagged in
 * @p seedSkipped (parallel to @p seedTracks; empty = write all), i.e. the seeds
 * seed deduplication skipped.
 */
inline void appendSeedTracks(edm4hep::TrackCollection& seedCollection, std::mutex& seedMutex,
                             const std::vector<PendingSeedTrack>& seedTracks, const std::vector<char>& seedSkipped) {
  for (std::size_t i = 0; i < seedTracks.size(); ++i) {
    if (i < seedSkipped.size() && seedSkipped[i]) {
      continue;
    }
    appendSeedTrack(seedCollection, seedMutex, seedTracks[i].state, seedTracks[i].hits);
  }
}

/**
 * @brief Anchor of the two-way CKF: the first (stem) state of @p track.
 *
 * Walks the track forward (stem to tip), so the anchor is where the first CKF
 * pass started: the innermost state for an inside-out first pass, the
 * outermost for an outside-in one. The second pass runs from there in the
 * opposite direction. The track must be forward-linked (copyFrom() does that).
 *
 * @return The anchor state, or std::nullopt if the track has no states.
 */
template <class track_proxy_t>
std::optional<typename track_proxy_t::ConstTrackStateProxy> findTwoWayAnchor(const track_proxy_t& track) {
  auto states = track.trackStates();
  if (states.begin() == states.end()) {
    return std::nullopt;
  }
  return typename track_proxy_t::ConstTrackStateProxy{*states.begin()};
}

/// Measurement indices (SourceLink::index()) of the three space points of a seed.
using SeedMeasurements = std::array<std::size_t, 3>;

/**
 * @brief Flags the seeds whose measurements are all on an already found track.
 *
 * Port of SeedCoverage from ACTS Examples' TrackFindingAlgorithm, which backs
 * its seedDeduplication option: the seeds are indexed by measurement once, then
 * every output track marks the seeds whose measurements it all contains, and
 * the CKF skips those seeds.
 */
class SeedCoverage {
public:
  explicit SeedCoverage(const std::vector<SeedMeasurements>& seeds)
      : m_covered(seeds.size(), false), m_counts(seeds.size(), 0) {
    for (std::size_t iSeed = 0; iSeed < seeds.size(); ++iSeed) {
      for (const std::size_t measurement : seeds[iSeed]) {
        m_measurementToSeeds[measurement].push_back(iSeed);
      }
    }
  }

  /// Flag every seed whose measurements @p track contains.
  void addCoverageFrom(const CKFTrackContainer::TrackProxy& track) {
    for (const auto& state : track.trackStatesReversed()) {
      if (!state.hasUncalibratedSourceLink()) {
        continue;
      }
      const auto it = m_measurementToSeeds.find(state.getUncalibratedSourceLink().get<SourceLink>().index());
      if (it == m_measurementToSeeds.end()) {
        continue;
      }
      for (const std::size_t iSeed : it->second) {
        if (m_counts[iSeed] == 0) {
          m_touched.push_back(iSeed);
        }
        if (++m_counts[iSeed] >= std::tuple_size_v<SeedMeasurements>) {
          m_covered[iSeed] = true;
        }
      }
    }

    for (const std::size_t iSeed : m_touched) {
      m_counts[iSeed] = 0;
    }
    m_touched.clear();
  }

  /// Whether an earlier track covers seed @p iSeed.
  bool isCovered(std::size_t iSeed) const { return m_covered[iSeed]; }

private:
  std::unordered_map<std::size_t, std::vector<std::size_t>> m_measurementToSeeds;
  std::vector<bool> m_covered;
  std::vector<std::uint32_t> m_counts; ///< per seed: its measurements on the current track
  std::vector<std::size_t> m_touched;  ///< seeds with a non-zero count, reset after each track
};

/**
 * @brief Owns the ACTS Combinatorial Kalman Filter and runs it over seeds.
 *
 * Owns the event-independent propagators and CKF (built once) and runs the
 * per-seed track finding/smoothing/conversion loop shared by the CKF tracking
 * algorithms. Each found track is smoothed, extrapolated back to the perigee
 * at the IP so its AtIP edm4hep track state (in particular D0/Z0) is well
 * defined and, when enabled, extrapolated to the calorimeter face to add an
 * AtCalorimeter track state.
 *
 * Build one instance (e.g. in the algorithm's initialize()) and reuse it: a
 * single instance is shared by concurrent findTracks() calls, each of which
 * binds its own event-local measurements/source links and uses its own local
 * track containers; the shared propagators/CKF are read-only, and writes to
 * the output collection are serialised by the caller's mutex. Non-copyable and
 * non-movable (it holds the propagators by unique_ptr).
 */
class CKFRunner {
public:
  struct Config {
    double chi2CutOff = 15;
    std::int32_t numMeasurementsCutOff = 10;
    double chi2CutOffOutlier = std::numeric_limits<double>::max();

    /// Run the CKF backward (outside-in): from the OUTER seed SP inward,
    /// through the seed's middle and inner SPs towards the beamline. When
    /// true, the caller must build seeds whose bound parameters live on the
    /// TOP (outer) SP's surface -- see estimateSeedParameters(..., propagateBackward).
    /// The found tracks are reversed after smoothing, so the output is
    /// ordered inside-out (AtFirstHit = innermost hit) in either direction.
    bool propagateBackward = false;
    bool extrapolateToCalo = false;
    std::size_t maxSteps = kDefaultMaxPropagationSteps;

    /// Whether a track that crosses both calorimeter sections gets an
    /// AtCalorimeter state for each of them. False (the default) keeps one
    /// state per track, at the first calo face the track reaches. See
    /// CaloStateAppender::addEndcapStateAfterBarrel.
    bool addEndcapCaloState = false;

    // Branch stopper: optionally terminate CKF branches early on too many
    // holes/outliers or low pT. Disabled by default (useBranchStopper = false).
    bool useBranchStopper = false;
    int bsMaxHoles = 2;
    int bsMaxOutliers = 2;
    int bsMinMeasurements = 6;
    double bsPtMin = 0.0; ///< GeV; <= 0 disables the pT branch stop
    int bsPtMinMeasurements = 3;

    /// Two-way CKF: after smoothing the first pass, run a second CKF pass in
    /// the opposite direction from the smoothed innermost/outermost state and
    /// splice its states onto the first-pass chain. The stitched track then
    /// goes through the same reference-surface extrapolation as the single-
    /// pass output. Disabled by default.
    bool doTwoWayCKF = false;

    /// Inflate the covariance passed to the second pass so the acceptance
    /// window is not artificially tight after smoothing. Ignored when
    /// doTwoWayCKF is false.
    bool inflateCovarianceTwoWay = true;

    /// Multiplicative inflation applied to the second-pass covariance when
    /// inflateCovarianceTwoWay is true.
    double twoWayInflateCovarianceFactor = 100.0;

    /// Seed deduplication, as ACTS Examples' seedDeduplication: skip a seed
    /// whose measurements are all on a track already output by the same
    /// findTracks() call (see SeedCoverage). Only applies when findTracks() is
    /// given the seeds' measurement indices. Disabled by default.
    bool seedDeduplication = false;

    /// Only output tracks with at least this many measurements mark seeds as
    /// covered; 0 lets every output track do so.
    std::size_t seedDeduplicationMinMeasurements = 0;

    /// Surface the fitted tracks are extrapolated to for the AtIP track state.
    /// When null (the default) a PerigeeSurface at the origin is used, i.e. the
    /// standard collider beamline parameterisation (d0/z0). A telescope client
    /// can instead pass a plane perpendicular to the beam so that beam-parallel
    /// tracks - which never approach the z-axis line - still have a reachable,
    /// well-defined reference.
    std::shared_ptr<const Acts::Surface> referenceSurface{nullptr};

    /// Optional ACTS track selection, applied to each track after the
    /// extrapolation to the reference surface.
    std::optional<Acts::TrackSelector::Config> trackSelector{};
  };

  /// Builds the event-independent propagators and CKF once. The event-local
  /// measurements and source links are bound per call in findTracks().
  ///
  /// The CKF propagator, the reference-surface extrapolator and (optionally)
  /// the calorimeter-face propagator depend only on the tracking geometry and
  /// field, so they are constructed here and reused read-only across events
  /// and threads. Without the separate reference extrapolator the CKF tracks
  /// would keep their parameters at a measurement surface and the AtIP track
  /// state would come out degenerate (omega=nan, D0=Z0=0). The reference is a
  /// PerigeeSurface at the origin unless Config::referenceSurface overrides it
  /// (e.g. a plane perpendicular to the beam for a telescope geometry).
  CKFRunner(const IActsGeoSvc& geo, const Config& cfg)
      : m_geo(geo), m_geoCtx(Acts::GeometryContext::dangerouslyDefaultConstruct()), m_maxSteps(cfg.maxSteps),
        m_propagateBackward(cfg.propagateBackward), m_useBranchStopper(cfg.useBranchStopper),
        m_bsMaxHoles(cfg.bsMaxHoles), m_bsMaxOutliers(cfg.bsMaxOutliers), m_bsMinMeasurements(cfg.bsMinMeasurements),
        m_bsPtMin(cfg.bsPtMin), m_bsPtMinMeasurements(cfg.bsPtMinMeasurements), m_doTwoWayCKF(cfg.doTwoWayCKF),
        m_inflateCovarianceTwoWay(cfg.inflateCovarianceTwoWay),
        m_twoWayInflateCovarianceFactor(cfg.twoWayInflateCovarianceFactor), m_seedDeduplication(cfg.seedDeduplication),
        m_seedDeduplicationMinMeasurements(cfg.seedDeduplicationMinMeasurements),
        m_selectingCuts{cfg.chi2CutOff, cfg.chi2CutOffOutlier, static_cast<std::size_t>(cfg.numMeasurementsCutOff)},
        m_trackFinder(std::make_unique<CombKalmanFilter>(makePropagator(geo, false))),
        m_referenceSurface(cfg.referenceSurface
                               ? cfg.referenceSurface
                               : Acts::Surface::makeShared<Acts::PerigeeSurface>(Acts::Vector3::Zero())),
        m_extrapolator(std::make_unique<CKFPropagator>(makePropagator(geo, false))),
        m_caloAppender(
            geo, m_geoCtx, m_magCtx,
            {.enabled = cfg.extrapolateToCalo, .addEndcapState = cfg.addEndcapCaloState, .maxSteps = cfg.maxSteps}) {
    if (cfg.trackSelector) {
      m_trackSelector.emplace(*cfg.trackSelector);
    }
  }

  CKFRunner(const CKFRunner&) = delete;
  CKFRunner(CKFRunner&&) = delete;
  CKFRunner& operator=(const CKFRunner&) = delete;
  CKFRunner& operator=(CKFRunner&&) = delete;

  /// Two-way CKF summary for the algorithm's finalize(): how many first-pass
  /// tracks got a second pass stitched on, and how many kept the single-pass
  /// track (the per-track reasons are debug messages in findTracks()).
  std::string twoWaySummary() const {
    return fmt::format("Two-way CKF: {} tracks extended by the second pass, {} kept single-pass (no anchor, second "
                       "pass failed or empty, no new measurement, or smoothing error).",
                       m_nTwoWayStitched.load(), m_nTwoWayFallbacks.load());
  }

  /// Run the CKF over @p paramseeds using the event-local @p measurements and
  /// @p sourceLinks, appending found tracks to @p trackCollection.
  /// @param caloMonitor Optional counters for the calorimeter-face extrapolation.
  /// @param seedMeasurements Optional measurement indices of each seed, parallel
  ///        to @p paramseeds. Needed for Config::seedDeduplication, which then
  ///        acts across the seeds of this call.
  /// @param seedSkipped Optional output, parallel to @p paramseeds: 1 for each
  ///        seed skipped by seed deduplication, else 0.
  template <class Alg>
  void findTracks(const Alg& alg, const ACTSTracking::MeasurementContainer& measurements,
                  const ACTSTracking::SourceLinkContainer& sourceLinks, const ACTSTracking::HitContainer& hits,
                  const std::vector<Acts::BoundTrackParameters>& paramseeds,
                  Acts::MagneticFieldProvider::Cache& magCache, edm4hep::TrackCollection& trackCollection,
                  std::mutex& trackMutex, const CaloExtrapMonitor* caloMonitor = nullptr,
                  const std::vector<SeedMeasurements>* seedMeasurements = nullptr,
                  std::vector<char>* seedSkipped = nullptr) const {
    alg.debug() << "Starting CKF track finding with " << paramseeds.size() << " seeds." << endmsg;
    if (seedSkipped != nullptr) {
      seedSkipped->assign(paramseeds.size(), 0);
    }

    // Seed deduplication: skip the seeds whose measurements are all on a track
    // already output from an earlier seed of this call.
    std::optional<SeedCoverage> seedCoverage;
    if (m_seedDeduplication && seedMeasurements != nullptr) {
      if (seedMeasurements->size() != paramseeds.size()) {
        throw std::invalid_argument("CKFRunner::findTracks: seedMeasurements must be parallel to paramseeds");
      }
      seedCoverage.emplace(*seedMeasurements);
    }
    std::size_t nSeedsSkipped = 0;

    // Bind the event-local measurements / source links. These, and the
    // extensions/options that point at them, are per-call locals so concurrent
    // findTracks() calls stay independent; the propagators, CKF and selector
    // config are shared read-only state.
    Acts::GainMatrixUpdater kfUpdater;
    ACTSTracking::MeasurementCalibrator measCal{measurements};

    SelectingTrackStateCreator<CKFTrackContainer> selectingTrackStateCreator(sourceLinks, measurements, measCal,
                                                                             m_selectingCuts);

    Acts::CombinatorialKalmanFilterExtensions<CKFTrackContainer> extensions;
    extensions.updater.connect<&Acts::GainMatrixUpdater::operator()<Acts::VectorMultiTrajectory>>(&kfUpdater);
    extensions.createTrackStates.template connect<&SelectingTrackStateCreator<CKFTrackContainer>::createTrackStates>(
        &selectingTrackStateCreator);
    if (m_useBranchStopper) {
      extensions.branchStopper.template connect<&CKFRunner::branchStopper>(this);
    }

    Acts::PropagatorPlainOptions pOptions{m_geoCtx, m_magCtx};
    pOptions.maxSteps = m_maxSteps;
    // Backward (outside-in): from the outer seed SP inward.
    if (m_propagateBackward) {
      pOptions.direction = Acts::Direction::Backward();
    }
    CKFTrackFinderOptions ckfOptions(m_geoCtx, m_magCtx, m_calCtx, extensions, pOptions);
    // Stop the inward pass at the reference surface, so it does not run on
    // into the opposite side of the vertex detector.
    ckfOptions.targetSurface = m_propagateBackward ? m_referenceSurface.get() : nullptr;

    // Two-way CKF: second pass propagates opposite to the first pass.
    //   Inside-out first pass  -> backward second pass (toward perigee).
    //   Outside-in first pass  -> forward second pass  (into outer tracker).
    // skipPrePropagationUpdate: the second pass re-seeds from the smoothed
    // anchor of the first pass, so the CKF must not re-apply the pre-
    // propagation Kalman update.
    Acts::PropagatorPlainOptions secondPOptions{m_geoCtx, m_magCtx};
    secondPOptions.maxSteps = m_maxSteps;
    secondPOptions.direction = m_propagateBackward ? Acts::Direction::Forward() : Acts::Direction::Backward();
    CKFTrackFinderOptions secondOptions(m_geoCtx, m_magCtx, m_calCtx, extensions, secondPOptions);
    secondOptions.targetSurface = m_propagateBackward ? nullptr : m_referenceSurface.get();
    secondOptions.skipPrePropagationUpdate = true;

    auto trackContainer = std::make_shared<Acts::VectorTrackContainer>();
    auto trackStateContainer = std::make_shared<Acts::VectorMultiTrajectory>();
    CKFTrackContainer tracks(trackContainer, trackStateContainer);

    // Access the track finder as const so concurrent findTracks() calls use
    // the read-only overload (the finder and propagators are shared state).
    const CombKalmanFilter& trackFinder = *m_trackFinder;

    for (std::size_t iseed = 0; iseed < paramseeds.size(); ++iseed) {
      if (seedCoverage && seedCoverage->isCovered(iseed)) {
        ++nSeedsSkipped;
        if (seedSkipped != nullptr) {
          (*seedSkipped)[iseed] = 1;
        }
        continue;
      }
      tracks.clear();
      auto result = trackFinder.findTracks(paramseeds.at(iseed), ckfOptions, tracks);
      if (!result.ok()) {
        alg.warning() << "Track fit error: " << result.error() << endmsg;
        continue;
      }

      for (const CKFTrackContainer::TrackProxy& trackItem : result.value()) {
        auto smoothed = tracks.makeTrack();
        smoothed.copyFrom(trackItem);
        auto smoothResult = Acts::smoothTrack(m_geoCtx, smoothed);
        if (!smoothResult.ok()) {
          alg.warning() << "Track smoothing error: " << smoothResult.error() << endmsg;
          continue;
        }

        // ---------------------------------------------------------------
        // Optional two-way CKF: run a second pass in the opposite
        // direction from the smoothed innermost/outermost state, then
        // splice its states onto the first-pass chain so a single
        // .previous() walk covers both passes. The stitched track goes
        // through the same reference-surface extrapolation as the
        // single-pass path.
        //   Inside-out (forward first pass): anchor = innermost state;
        //     second (backward) pass extends the chain toward perigee.
        //   Outside-in (backward first pass): anchor = outermost state;
        //     second (forward) pass extends the chain into the outer tracker,
        //     and the stitched track is smoothed.
        // ---------------------------------------------------------------
        std::optional<CKFTrackContainer::TrackProxy> stitchedOpt;
        if (m_doTwoWayCKF) {
          using ConstTP = CKFTrackContainer::ConstTrackProxy;

          ConstTP constSmoothed(smoothed);
          const auto anchor = findTwoWayAnchor(constSmoothed);

          if (!anchor.has_value()) {
            alg.debug() << "TwoWayCKF: no anchor state found, falling back to single-pass output." << endmsg;
          } else {
            const auto anchorIdx = anchor->index();

            Acts::BoundTrackParameters params2 = constSmoothed.createParametersFromState(*anchor);
            if (m_inflateCovarianceTwoWay) {
              auto cov2 = *params2.covariance();
              cov2 *= m_twoWayInflateCovarianceFactor;
              params2 = Acts::BoundTrackParameters(params2.referenceSurface().getSharedPtr(), params2.parameters(),
                                                   cov2, params2.particleHypothesis());
            }

            // Start the second pass from a root branch carrying the first-pass
            // summary (nMeasurements/nHoles/nOutliers/chi2/nDoF) but no states:
            // the CKF then increments these counters, so the stitched track
            // ends up with the totals for both passes, and the branch stopper
            // sees the full track rather than just the second-pass part
            auto secondRoot = tracks.makeTrack();
            secondRoot.copyFromWithoutStates(smoothed);
            auto secondResult = trackFinder.findTracks(params2, secondOptions, tracks, secondRoot);
            // The second pass can also return a track with no states at all
            // (first seen once endcap-disk seeding was enabled). Copying it
            // leaves secondTrack without a stem index, so trackStates() below
            // throws "Track has no stem index" and the whole event aborts;
            // now treating it like an empty result instead. Additionally, if
            // the CKF returns  multiple branches, choose the best one
            // explicitly: most measurements, then lowest chi2.
            const CKFTrackContainer::TrackProxy* bestSecondTrack = nullptr;
            if (secondResult.ok()) {
              const auto& secondCandidates = secondResult.value();
              for (std::size_t candidateIndex = 0; candidateIndex < secondCandidates.size(); ++candidateIndex) {
                const auto& candidate = secondCandidates[candidateIndex];
                if (candidate.nTrackStates() == 0) {
                  continue;
                }
                if (bestSecondTrack == nullptr || candidate.nMeasurements() > bestSecondTrack->nMeasurements() ||
                    (candidate.nMeasurements() == bestSecondTrack->nMeasurements() &&
                     candidate.chi2() < bestSecondTrack->chi2())) {
                  bestSecondTrack = &candidate;
                }
              }
            }
            const bool secondEmpty = !secondResult.ok() || bestSecondTrack == nullptr;
            if (secondEmpty) {
              alg.debug() << "TwoWayCKF: second pass "
                          << (!secondResult.ok()             ? std::string("FAILED: ") + secondResult.error().message()
                              : secondResult.value().empty() ? std::string("returned EMPTY")
                                                             : std::string("returned no tracks with states"))
                          << ", falling back to single-pass output." << endmsg;
            } else if (bestSecondTrack->nMeasurements() <= smoothed.nMeasurements()) {
              alg.debug() << "TwoWayCKF: second pass found no new measurement, falling back to single-pass output."
                          << endmsg;
            } else {
              auto secondTrack = tracks.makeTrack();
              secondTrack.copyFrom(*bestSecondTrack);

              // Same stitching for both directions. The CKF creates no state
              // on the anchor surface, so after reverseTrackStates() tipIndex()
              // is the second-pass state next to the anchor: link the anchor's
              // .previous() to it and keep the first-pass tip. A .previous()
              // walk from the tip then runs through the first pass, the anchor
              // and the second pass: outermost -> innermost for inside-out,
              // innermost -> outermost for outside-in.
              auto junctionJacobian = secondTrack.reverseTrackStates(true);
              auto anchorState = tracks.trackStateContainer().getTrackState(anchorIdx);
              const auto anchorPrevious = anchorState.previous();
              const Acts::BoundMatrix anchorJacobian = anchorState.jacobian();
              anchorState.previous() = secondTrack.tipIndex();
              if (junctionJacobian) {
                anchorState.jacobian() = *junctionJacobian;
              }
              secondTrack.tipIndex() = smoothed.tipIndex();
              secondTrack.linkForward();

              // Outside-in: the forward second pass found the outer-tracker
              // hits, where the calo extrapolation starts, so smooth the
              // stitched track to give them smoothed parameters, as the ACTS
              // examples do for reverse search. Inside-out needs no smoothing:
              // its second-pass states are the inner ones, and the perigee
              // target already sets the IP parameters.
              const Acts::Result<void> stitchedSmoothResult =
                  m_propagateBackward ? Acts::smoothTrack(m_geoCtx, secondTrack) : Acts::Result<void>::success();
              if (!stitchedSmoothResult.ok()) {
                alg.warning() << "TwoWayCKF: stitched-track smoothing error: " << stitchedSmoothResult.error()
                              << ", falling back to single-pass output." << endmsg;
                anchorState.previous() = anchorPrevious;
                anchorState.jacobian() = anchorJacobian;
              } else {
                stitchedOpt = secondTrack;
              }
            }
          }
          // Counted here rather than reported as error per track; see twoWaySummary().
          ++(stitchedOpt ? m_nTwoWayStitched : m_nTwoWayFallbacks);
        }

        // Pick the track to emit: stitched (if two-way succeeded), else
        // smoothed. Both go through the same reference-surface extrapolation
        // + calo-face append + edm4hep conversion below, so the caller sees
        // the same output shape regardless of two-way mode.
        CKFTrackContainer::TrackProxy trackTip = stitchedOpt.value_or(smoothed);

        // A backward first pass leaves the innermost state at the tip, with or
        // without a stitched second pass. Reverse the states so the track is
        // ordered inside-out like a forward one. Only after the two-way step,
        // which needs the first pass
        if (m_propagateBackward) {
          trackTip.reverseTrackStates(true);
        }

        // Extrapolate the (stitched or smoothed) track to the reference
        // surface (the IP perigee by default, or a beam-perpendicular plane
        // for telescope clients) so its track-level parameters (and hence
        // the AtIP edm4hep TrackState) are defined there, not at the
        // innermost measurement surface. Must happen before
        // ACTS2edm4hep_track, which fills the AtIP state. Include the material
        // crossed on the way (beam pipe) in the covariance.
        using ExtrapolationOptions =
            CKFPropagator::Options<Acts::ActorList<Acts::DefaultActor, Acts::MaterialInteractor>>;
        ExtrapolationOptions exOptions(m_geoCtx, m_magCtx);
        exOptions.maxSteps = m_maxSteps;
        const CKFPropagator& extrapolator = *m_extrapolator;
        auto exResult = Acts::extrapolateTrackToReferenceSurface(trackTip, *m_referenceSurface, extrapolator, exOptions,
                                                                 Acts::TrackExtrapolationStrategy::firstOrLast);
        if (!exResult.ok()) {
          alg.warning() << "Reference-surface extrapolation error: " << exResult.error() << endmsg;
          continue;
        }
        if (m_trackSelector && !m_trackSelector->isValidTrack(trackTip)) {
          continue;
        }

        auto track = ACTSTracking::ACTS2edm4hep_track(m_geoCtx, m_magCtx, trackTip, hits, m_geo.magneticField());

        // Calo-face state is only appended to the final (stitched or
        // single-pass) output track, so it runs at most once per emitted
        // track regardless of two-way mode.
        m_caloAppender.addCaloState(alg, trackTip, track, magCache, caloMonitor);

        {
          std::lock_guard lock{trackMutex};
          trackCollection.push_back(track);
        }

        // Only emitted tracks (past the track selector) cover seeds.
        if (seedCoverage && trackTip.nMeasurements() >= m_seedDeduplicationMinMeasurements) {
          seedCoverage->addCoverageFrom(trackTip);
        }
      }
    }

    if (seedCoverage) {
      m_nDedupSeeds += paramseeds.size();
      m_nDedupSkipped += nSeedsSkipped;
      alg.debug() << "Seed deduplication: skipped " << nSeedsSkipped << " of " << paramseeds.size() << " seeds."
                  << endmsg;
    }
  }

  /// Seed-deduplication totals over all findTracks() calls so far.
  std::string seedDeduplicationSummary() const {
    const std::size_t n = m_nDedupSeeds.load();
    const std::size_t skipped = m_nDedupSkipped.load();
    return fmt::format("Seed deduplication: skipped {} of {} seeds ({:.1f}%), all of whose hits were on an earlier "
                       "track.",
                       skipped, n, n > 0 ? 100.0 * static_cast<double>(skipped) / static_cast<double>(n) : 0.0);
  }

private:
  /// CKF branch stopper: drop a branch whose |pT| falls below threshold, or
  /// that has too many holes/outliers (keeping it if it already has enough
  /// measurements). Only connected when Config::useBranchStopper is set.
  Acts::CombinatorialKalmanFilterBranchStopperResult
  branchStopper(const CKFTrackContainer::TrackProxy& track,
                const CKFTrackContainer::TrackStateProxy& trackState) const {
    using Result = Acts::CombinatorialKalmanFilterBranchStopperResult;

    const int nMeas = static_cast<int>(track.nMeasurements());

    // pT branch stop: once the branch has enough measurements for the momentum
    // estimate to be reliable, drop it if |pT| has fallen below threshold.
    if (m_bsPtMin > 0.0 && nMeas >= m_bsPtMinMeasurements) {
      const auto& params = trackState.hasFiltered() ? trackState.filtered() : trackState.predicted();
      const double theta = params[Acts::eBoundDir1];
      const double qOverP = params[Acts::eBoundQOverP];
      if (qOverP != 0.0) {
        const double pt = std::abs(std::sin(theta) / qOverP); // native momentum units
        if (pt < m_bsPtMin * Acts::UnitConstants::GeV) {
          return Result::StopAndDrop;
        }
      }
    }

    // Hole / outlier branch stop.
    const bool tooManyHoles = static_cast<int>(track.nHoles()) > m_bsMaxHoles;
    const bool tooManyOutliers = static_cast<int>(track.nOutliers()) > m_bsMaxOutliers;
    if (!(tooManyHoles || tooManyOutliers)) {
      return Result::Continue;
    }
    // Keep the branch if it already has enough measurements, otherwise drop it.
    return (nMeas >= m_bsMinMeasurements) ? Result::StopAndKeep : Result::StopAndDrop;
  }

  const IActsGeoSvc& m_geo;
  Acts::GeometryContext m_geoCtx;
  Acts::MagneticFieldContext m_magCtx{};
  Acts::CalibrationContext m_calCtx{};
  std::size_t m_maxSteps = kDefaultMaxPropagationSteps;
  bool m_propagateBackward = false;
  bool m_useBranchStopper = false;
  int m_bsMaxHoles = 2;
  int m_bsMaxOutliers = 2;
  int m_bsMinMeasurements = 6;
  double m_bsPtMin = 0.0;
  int m_bsPtMinMeasurements = 3;
  bool m_doTwoWayCKF = false;
  bool m_inflateCovarianceTwoWay = true;
  double m_twoWayInflateCovarianceFactor = 100.0;
  bool m_seedDeduplication = false;
  std::size_t m_seedDeduplicationMinMeasurements = 0;
  SelectingTrackStateCreator<CKFTrackContainer>::Cuts m_selectingCuts;

  std::unique_ptr<CombKalmanFilter> m_trackFinder;
  std::shared_ptr<const Acts::Surface> m_referenceSurface;
  std::unique_ptr<CKFPropagator> m_extrapolator;
  CaloStateAppender m_caloAppender;
  std::optional<Acts::TrackSelector> m_trackSelector;

  // Seed-deduplication totals, updated by concurrent findTracks() calls.
  mutable std::atomic<std::size_t> m_nDedupSeeds{0};
  mutable std::atomic<std::size_t> m_nDedupSkipped{0};
  // Two-way CKF counters: findTracks() is const and runs concurrently.
  mutable std::atomic<std::size_t> m_nTwoWayStitched{0};
  mutable std::atomic<std::size_t> m_nTwoWayFallbacks{0};
};

} // namespace ACTSTracking
