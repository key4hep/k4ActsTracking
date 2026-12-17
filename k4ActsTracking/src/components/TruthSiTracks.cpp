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

// Ideal silicon pattern recognition: all silicon hits of a generated charged particle, found via the
// digi-to-sim links, form one track. It provides a silicon-only reference that does not depend on the
// efficiency of the pattern recognition (ConformalTracking attaches the silicon-wrapper hit to only a
// fraction of the low-momentum tracks).
//
// The track state at the IP is the true helix at the production vertex; WireTrackExtension starts its
// fit from it with a loose covariance, so the fitted parameters are determined by the hits.

#include "edm4hep/MCParticleCollection.h"
#include "edm4hep/TrackCollection.h"
#include "edm4hep/TrackerHitSimTrackerHitLinkCollection.h"

#include "Gaudi/Property.h"
#include "k4FWCore/Transformer.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <vector>

using LinkColl = edm4hep::TrackerHitSimTrackerHitLinkCollection;

struct TruthSiTracks final : k4FWCore::Transformer<edm4hep::TrackCollection(const edm4hep::MCParticleCollection&,
                                                                            const std::vector<const LinkColl*>&)> {
  TruthSiTracks(const std::string& name, ISvcLocator* svcLoc)
      : Transformer(name, svcLoc,
                    {KeyValues("MCParticles", {"MCParticles"}),
                     KeyValues("InputLinks",
                               {"VTXBSimDigiLinks", "VTXDSimDigiLinks", "SiWrBSimDigiLinks", "SiWrDSimDigiLinks"})},
                    {KeyValues("OutputTracks", {"TruthSiTracks"})}) {}

  edm4hep::TrackCollection operator()(const edm4hep::MCParticleCollection& particles,
                                      const std::vector<const LinkColl*>& linkCollections) const override {
    // MCParticle index -> (sim time, inward-moving, hit)
    std::map<int, std::vector<std::tuple<double, bool, edm4hep::TrackerHit>>> candidatesOf;
    for (const auto* links : linkCollections) {
      for (const auto& link : *links) {
        const auto simHit = link.getTo();
        if (simHit.isProducedBySecondary()) {
          continue;
        }
        const auto x = simHit.getPosition();
        const auto p = simHit.getMomentum();
        const bool inward = x.x * p.x + x.y * p.y < 0.;
        candidatesOf[simHit.getParticle().getObjectID().index].emplace_back(simHit.getTime(), inward, link.getFrom());
      }
    }
    // Only the first outward pass: hits in time order up to the first one with inward transverse
    // momentum (low-momentum muons scattered back from the calorimeter cross the silicon wrapper again,
    // loopers turn around)
    std::map<int, std::vector<edm4hep::TrackerHit>> hitsOf;
    for (auto& [index, candidates] : candidatesOf) {
      std::sort(candidates.begin(), candidates.end(),
                [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
      auto& hits = hitsOf[index];
      for (const auto& [time, inward, hit] : candidates) {
        if (inward) {
          break;
        }
        hits.push_back(hit);
      }
    }

    edm4hep::TrackCollection tracks;
    for (const auto& mc : particles) {
      if (mc.getGeneratorStatus() != 1 || mc.getCharge() == 0) {
        continue;
      }
      const auto it = hitsOf.find(mc.getObjectID().index);
      if (it == hitsOf.end() || it->second.size() < m_minHits) {
        continue;
      }
      auto track = tracks.create();
      for (const auto& hit : it->second) {
        track.addToTrackerHits(hit);
      }
      // LCIO convention: reference point at the production vertex, d0 = z0 = 0,
      // sign(omega) = sign(charge) for Bz > 0
      const auto p = mc.getMomentum();
      const auto v = mc.getVertex();
      const double pt = std::hypot(p.x, p.y);
      edm4hep::TrackState state;
      state.location = edm4hep::TrackState::AtIP;
      state.phi = std::atan2(p.y, p.x);
      state.tanLambda = p.z / pt;
      state.omega = mc.getCharge() * 0.299792458e-3 * m_bz / pt;
      state.referencePoint = edm4hep::Vector3f(v.x, v.y, v.z);
      track.addToTrackStates(state);
    }
    return tracks;
  }

private:
  Gaudi::Property<unsigned> m_minHits{this, "MinHits", 3, "Minimum number of silicon hits"};
  Gaudi::Property<double> m_bz{this, "Bz_T", 2.0, "Magnetic field at the IP [T]"};
};

DECLARE_COMPONENT(TruthSiTracks)
