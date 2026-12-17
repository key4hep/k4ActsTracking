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

// Replaces the drift radius of SenseWireHits by the true distance of closest
// approach of the particle trajectory to the sense wire, smeared with a Gaussian.
//
// WireTrackerDigi_v01 takes the distance of the Geant4 step position to the wire,
// which in the DCH cells is in general not the closest approach of the trajectory
// (biased towards larger radii, tail up to ~1.5 mm). Here the trajectory is
// approximated inside the cell by the straight line through the SimTrackerHit
// position along its momentum, which is exact to < 1 um for p > 0.1 GeV.
//
// Option CutAfterFirstTurn: hits created after the first turn of the generated particle (first
// SimTrackerHit of a generator-status-1 particle with inward transverse momentum) are dropped, so that
// only the first outward pass of a looper is used.
//
// The true left/right sign (ACTS StrawSurface convention, +1/-1) is stored in SenseWireHit::type
// for diagnostics.

#include "edm4hep/EventHeaderCollection.h"
#include "edm4hep/SenseWireHitCollection.h"
#include "edm4hep/SimTrackerHit.h"
#include "edm4hep/TrackerHitSimTrackerHitLinkCollection.h"

#include "Gaudi/Property.h"
#include "k4FWCore/Transformer.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <tuple>
#include <unordered_map>

namespace {

Eigen::Vector3d toEigen(const edm4hep::Vector3d& v) { return {v.x, v.y, v.z}; }
Eigen::Vector3d toEigen(const edm4hep::Vector3f& v) { return {v.x, v.y, v.z}; }

/// Unit vector along the wire, see WireTrackerDigi_v01:
/// RotationZ(azimuthal angle) * RotationX(stereo angle) * e_z
Eigen::Vector3d wireDirection(const edm4hep::SenseWireHit& hit) {
  const double a = hit.getWireStereoAngle(), phi = hit.getWireAzimuthalAngle();
  return {std::sin(a) * std::sin(phi), -std::sin(a) * std::cos(phi), std::cos(a)};
}

/// Distance of two lines given by a point and a unit direction each
double lineDistance(const Eigen::Vector3d& p1, const Eigen::Vector3d& d1, const Eigen::Vector3d& p2,
                    const Eigen::Vector3d& d2) {
  const Eigen::Vector3d n = d1.cross(d2);
  const double nNorm = n.norm();
  if (nNorm < 1e-12) { // parallel lines
    const Eigen::Vector3d v = p2 - p1;
    return (v - v.dot(d1) * d1).norm();
  }
  return std::abs((p2 - p1).dot(n)) / nNorm;
}

} // namespace

using HitColl = edm4hep::SenseWireHitCollection;
using LinkColl = edm4hep::TrackerHitSimTrackerHitLinkCollection;
using HeaderColl = edm4hep::EventHeaderCollection;

struct SenseWireHitTruthSmearing final
    : k4FWCore::MultiTransformer<std::tuple<HitColl, LinkColl>(const HitColl&, const LinkColl&, const HeaderColl&)> {
  SenseWireHitTruthSmearing(const std::string& name, ISvcLocator* svcLoc)
      : MultiTransformer(
            name, svcLoc,
            {KeyValues("InputHits", {"DCHDigis"}), KeyValues("InputLinks", {"DCHDigisSimLinks"}),
             KeyValues("HeaderName", {"EventHeader"})},
            {KeyValues("OutputHits", {"DCHTruthDigis"}), KeyValues("OutputLinks", {"DCHTruthDigisSimLinks"})}) {}

  std::tuple<HitColl, LinkColl> operator()(const HitColl& hits, const LinkColl& links,
                                           const HeaderColl& headers) const override {
    std::uint64_t seed = m_seed.value();
    if (!headers.empty()) {
      seed ^= (headers[0].getEventNumber() << 20) ^ headers[0].getRunNumber();
    }
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> gauss(0., m_resolution.value());

    std::unordered_map<int, edm4hep::SimTrackerHit> simHitOf;
    for (const auto& link : links) {
      simHitOf.emplace(link.getFrom().getObjectID().index, link.getTo());
    }

    double turnTime = std::numeric_limits<double>::infinity();
    if (m_cutAfterFirstTurn) {
      for (const auto& [index, simHit] : simHitOf) {
        const auto x = simHit.getPosition();
        const auto p = simHit.getMomentum();
        if (!simHit.isProducedBySecondary() && simHit.getParticle().getGeneratorStatus() == 1 &&
            x.x * p.x + x.y * p.y < 0.) {
          turnTime = std::min(turnTime, static_cast<double>(simHit.getTime()));
        }
      }
    }

    HitColl outHits;
    LinkColl outLinks;
    for (const auto& hit : hits) {
      const auto it = simHitOf.find(hit.getObjectID().index);
      if (it != simHitOf.end() && it->second.getTime() >= turnTime) {
        continue;
      }
      auto newHit = hit.clone();
      if (it == simHitOf.end()) {
        warning() << "No SimTrackerHit linked to SenseWireHit " << hit.getObjectID().index
                  << ", keeping its drift radius" << endmsg;
        outHits.push_back(newHit);
        continue;
      }
      const auto& simHit = it->second;
      const Eigen::Vector3d trackDir = toEigen(simHit.getMomentum()).normalized();
      const Eigen::Vector3d wireDir = wireDirection(hit);
      const double dca = lineDistance(toEigen(simHit.getPosition()), trackDir, toEigen(hit.getPosition()), wireDir);
      newHit.setDistanceToWire(std::max(0., dca + gauss(rng)));
      newHit.setDistanceToWireError(m_resolution.value());
      // true left/right sign in the ACTS StrawSurface convention: sign(d . (e_wire x p)),
      // d = vector from the wire to the track (the ACTS 44 documentation of LineSurface states the
      // opposite sign; this one was determined empirically: inverted signs give chi2/ndf ~ 7000);
      // stored in the otherwise unused type field
      const double side = (toEigen(simHit.getPosition()) - toEigen(hit.getPosition())).dot(wireDir.cross(trackDir));
      newHit.setType(side > 0 ? 1 : -1);
      outHits.push_back(newHit);

      auto link = outLinks.create();
      link.setFrom(edm4hep::SenseWireHit(newHit));
      link.setTo(simHit);
    }
    return std::make_tuple(std::move(outHits), std::move(outLinks));
  }

private:
  Gaudi::Property<double> m_resolution{this, "Resolution_mm", 0.1, "Gaussian drift-radius resolution [mm]"};
  Gaudi::Property<bool> m_cutAfterFirstTurn{this, "CutAfterFirstTurn", false,
                                            "Drop hits created after the first turn of the generated particle"};
  Gaudi::Property<std::uint64_t> m_seed{this, "Seed", 4357, "Base seed, combined with event and run number"};
};

DECLARE_COMPONENT(SenseWireHitTruthSmearing)
