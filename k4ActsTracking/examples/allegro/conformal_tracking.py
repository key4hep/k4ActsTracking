#
# Copyright (c) 2014-2024 Key4hep-Project.
#
# This file is part of Key4hep.
# See https://key4hep.github.io/key4hep-doc/ for further info.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

# Original ALLEGROTracking implementation by Oliver Kortner and Julia Okfen
# (Max Planck Institute for Physics), 6 December 2026. See examples/allegro/README.md.

#
# ConformalTracking (k4Reco) for the ALLEGRO silicon hits.
#
#   "fccconfig": single step over all silicon collections, as in FCC-config
#                FCCee/FullSim/ALLEGRO/ALLEGRO_common/run_digi_reco_common.py
#   "steps":     CLD-like sequence (CLDConfig/Tracking/ConformalTracking.py): tracks are built in the
#                vertex detector with increasingly loose cell-angle cuts, then extended into the
#                silicon wrapper. With a single step the 1.7 m long cell between the outer vertex
#                layer and the wrapper fails the cell-angle cut for low-momentum tracks, so the
#                wrapper hit is attached to only 2 % (1 GeV) and 35 % (5 GeV) of the muon tracks.
#

from Gaudi.Configuration import INFO
from Configurables import ConformalTracking
from conformal_tracking_utils import configure_conformal_tracking_steps

SI_HITS = ["VTXBDigis", "VTXDDigis", "SiWrBDigis", "SiWrDDigis"]
SI_LINKS = ["VTXBSimDigiLinks", "VTXDSimDigiLinks", "SiWrBSimDigiLinks", "SiWrDSimDigiLinks"]


def _step(
    collections, cell_angle, chi2, min_clusters, max_distance, high_pt_cut, flags, functions
):
    return {
        "collections": collections,
        "params": {
            "MaxCellAngle": cell_angle,
            "MaxCellAngleRZ": cell_angle,
            "Chi2Cut": chi2,
            "MinClustersOnTrack": min_clusters,
            "MaxDistance": max_distance,
            "SlopeZRange": 10.0,
            "HighPTCut": high_pt_cut,
        },
        "flags": flags,
        "functions": functions,
    }


def steps_fccconfig():
    return {
        "SiliconTracking": _step(
            SI_HITS,
            0.01,
            100,
            3,
            0.05,
            10.0,
            ["HighPTFit", "VertexToTracker"],
            ["CombineCollections", "BuildNewTracks"],
        )
    }


def steps_cld_like(wrapper_cell_angle=0.1, wrapper_max_distance=0.05, wrapper_chi2=2000):
    vtx = ["VTXBDigis", "VTXDDigis"]
    return {
        "VertexBarrel": _step(
            ["VTXBDigis"],
            0.01,
            100,
            4,
            0.05,
            10.0,
            ["HighPTFit", "VertexToTracker"],
            ["CombineCollections", "BuildNewTracks"],
        ),
        "VertexDisks": _step(
            ["VTXDDigis"],
            0.01,
            100,
            4,
            0.05,
            10.0,
            ["HighPTFit", "VertexToTracker"],
            ["CombineCollections", "ExtendTracks"],
        ),
        "LowerCellAngle1": _step(
            vtx,
            0.05,
            100,
            4,
            0.05,
            10.0,
            ["HighPTFit", "VertexToTracker", "RadialSearch"],
            ["CombineCollections", "BuildNewTracks"],
        ),
        "LowerCellAngle2": _step(
            [],
            0.1,
            2000,
            3,
            0.05,
            10.0,
            ["HighPTFit", "VertexToTracker", "RadialSearch"],
            ["BuildNewTracks", "SortTracks"],
        ),
        "Wrapper": _step(
            ["SiWrBDigis", "SiWrDDigis"],
            wrapper_cell_angle,
            wrapper_chi2,
            3,
            wrapper_max_distance,
            1.0,
            ["HighPTFit", "VertexToTracker", "RadialSearch"],
            ["CombineCollections", "ExtendTracks"],
        ),
    }


def conformal_tracking(
    output="ConformalSiTracks", config="steps", name="ConformalTracking", **wrapper
):
    alg = ConformalTracking(
        name,
        TrackerHitCollectionNames=SI_HITS,
        RelationsNames=SI_LINKS,
        MCParticleCollectionName=["MCParticles"],
        SiTrackCollectionName=output,
        MainTrackerHitCollectionNames=[],
        VertexBarrelHitCollectionNames=["VTXBDigis"],
        VertexEndcapHitCollectionNames=["VTXDDigis"],
        DebugPlots=False,
        DebugTiming=False,
        MaxHitInvertedFit=0,
        MinClustersOnTrackAfterFit=3,
        RetryTooManyTracks=False,
        SortTreeResults=True,
        ThetaRange=0.05,
        TooManyTracks=100000,
        trackPurity=0.7,
        # ALLEGRO system IDs (DetID_ECAL_Barrel, DetID_ECAL_Endcap); needs k4Reco with key4hep/k4Reco#72
        ECalBarrelFaceSystemID=4,
        ECalEndcapFaceSystemID=5,
        OutputLevel=INFO,
    )
    configure_conformal_tracking_steps(
        alg, steps_cld_like(**wrapper) if config == "steps" else steps_fccconfig()
    )
    return alg
