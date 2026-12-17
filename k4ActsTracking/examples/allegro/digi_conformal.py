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
# Digitisation of the ALLEGRO tracker hits (silicon + wire tracker) and silicon-only
# track finding with ConformalTracking.
#
# Output: ConformalSiTracks, ConformalSiTracksSteps (edm4hep::Track with TrackerHitPlane hits) and the
# SenseWireHits of the DCH or STT, i.e. the input of the ACTS based wire-tracker
# extension.
#
# Settings follow FCC-config FCCee/FullSim/ALLEGRO/ALLEGRO_common/run_digi_reco_common.py
# (commit cdbe12b, 2026-10-29).
#
# Usage:
#   k4run digi_conformal.py --detector ALLEGRO_o1_v04 --IOSvc.Input sim.root --IOSvc.Output digi.root
#

import math
import os
import sys

from Gaudi.Configuration import INFO
from Configurables import (
    DDPlanarDigi,
    EventDataSvc,
    GeoSvc,
    UniqueIDGenSvc,
    WireTrackerDigi_v01,
)
from k4FWCore import ApplicationMgr, IOSvc
from k4FWCore.parseArgs import parser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from conformal_tracking import conformal_tracking  # noqa: E402

parser.add_argument(
    "--detector",
    default="ALLEGRO_o1_v04",
    choices=["ALLEGRO_o1_v04", "ALLEGRO_o2_v01"],
    help="ALLEGRO_o1_v04: drift chamber, ALLEGRO_o2_v01: straw tube tracker",
)
parser.add_argument(
    "--zResolution",
    type=float,
    default=30.0,
    help="Resolution of the coordinate along the wire [mm]",
)
parser.add_argument(
    "--compact",
    default=None,
    help="Compact file of a geometry variant (default: $K4GEO/FCCee/ALLEGRO/compact/<detector>/<detector>.xml); "
    "must describe the same detector type as --detector",
)
opts = parser.parse_known_args()[0]

# ---------------------------------------------------------------------------
# Wire tracker (DCH or STT)
# ---------------------------------------------------------------------------
if opts.detector == "ALLEGRO_o1_v04":
    wire = dict(
        sim="DCHCollection",
        digi="DCHDigis",
        links="DCHDigisSimLinks",
        name="DCH_v2",
        is_stt=False,
        window_ns=450.0,
    )
else:
    wire = dict(
        sim="STTCollection",
        digi="STTDigis",
        links="STTDigisSimLinks",
        name="STT_o1_v01",
        is_stt=True,
        window_ns=600.0,
    )

# ---------------------------------------------------------------------------
# Services
# ---------------------------------------------------------------------------
geoservice = GeoSvc("GeoSvc")
geoservice.detectors = [
    opts.compact
    or os.path.join(
        os.environ["K4GEO"], "FCCee/ALLEGRO/compact", opts.detector, opts.detector + ".xml"
    )
]
geoservice.OutputLevel = INFO

io_svc = IOSvc("IOSvc")

# ---------------------------------------------------------------------------
# Silicon digitisation (DDPlanarDigi)
# ---------------------------------------------------------------------------
# Constants from the ALLEGRO DectDimensions.xml (first definition wins):
# 3 inner + 2 outer vertex barrel layers, 3 vertex disks, 1 silicon-wrapper layer
# with 50 um pitch (binary readout). Vertex: 3 um (DRD3 OCTOPUS assumption of FCC-config).
nInnerVertexLayers = 3
nOuterVertexLayers = 2
nVertexDisks = 3
nSiWrLayers = 1
vtxRes = 0.003  # mm
vtxResT = 5.0  # ns
siWrRes = 0.050 / math.sqrt(12)  # mm
siWrResT = 0.040  # ns


def planar_digi(name, simColl, subdet, outColl, linkColl, res, resT, nLayers):
    return DDPlanarDigi(
        name,
        IsStrip=False,
        ResolutionU=[res] * nLayers,
        ResolutionV=[res] * nLayers,
        ResolutionT=[resT] * nLayers,
        SimTrackHitCollectionName=[simColl],
        SimTrkHitRelCollection=[linkColl],
        SubDetectorName=subdet,
        TrackerHitCollectionName=[outColl],
        ForceHitsOntoSurface=True,
        CellIDBits=32,
        OutputLevel=INFO,
    )


siDigitizers = [
    planar_digi(
        "VXDBarrelDigitizer",
        "VertexBarrelCollection",
        "Vertex",
        "VTXBDigis",
        "VTXBSimDigiLinks",
        vtxRes,
        vtxResT,
        nInnerVertexLayers + nOuterVertexLayers,
    ),
    planar_digi(
        "VXDEndcapDigitizer",
        "VertexEndcapCollection",
        "VertexDisks",
        "VTXDDigis",
        "VTXDSimDigiLinks",
        vtxRes,
        vtxResT,
        nVertexDisks,
    ),
    planar_digi(
        "SiWrBarrelDigitizer",
        "SiWrBCollection",
        "SiWrB",
        "SiWrBDigis",
        "SiWrBSimDigiLinks",
        siWrRes,
        siWrResT,
        nSiWrLayers,
    ),
    planar_digi(
        "SiWrEndcapDigitizer",
        "SiWrDCollection",
        "SiWrD",
        "SiWrDDigis",
        "SiWrDSimDigiLinks",
        siWrRes,
        siWrResT,
        nSiWrLayers,
    ),
]

# ---------------------------------------------------------------------------
# Wire tracker digitisation -> edm4hep::SenseWireHit
# ---------------------------------------------------------------------------
wireDigitizer = WireTrackerDigi_v01(
    "WireTrackerDigitizer",
    InputSimHitCollection=[wire["sim"]],
    OutputDigihitCollection=[wire["digi"]],
    OutputLinkCollection=[wire["links"]],
    DCH_name=wire["name"],
    zResolution_mm=opts.zResolution,
    xyResolution_mm=0.1,
    Deadtime_ns=400.0,
    GasType=0,  # He(90%)-Isobutane(10%)
    ReadoutWindowStartTime_ns=1.0,
    ReadoutWindowDuration_ns=wire["window_ns"],
    DriftVelocity_um_per_ns=-1.0,  # chosen from GasType
    SignalVelocity_mm_per_ns=200.0,
    isSTT=wire["is_stt"],
    OutputLevel=INFO,
)

# ---------------------------------------------------------------------------
# Silicon-only track finding (configurations in conformal_tracking.py):
#   ConformalSiTracks:      single step as in FCC-config
#   ConformalSiTracksSteps: CLD-like steps, vertex first, then extension into the wrapper
# ---------------------------------------------------------------------------
conformalTrackings = [
    conformal_tracking(output="ConformalSiTracks", config="fccconfig", name="ConformalTracking"),
    conformal_tracking(
        output="ConformalSiTracksSteps", config="steps", name="ConformalTrackingSteps"
    ),
]

ApplicationMgr(
    TopAlg=siDigitizers + [wireDigitizer] + conformalTrackings,
    EvtSel="NONE",
    EvtMax=-1,
    ExtSvc=[
        geoservice,
        EventDataSvc("EventDataSvc"),
        UniqueIDGenSvc("UniqueIDGenSvc"),
        "RndmGenSvc",
    ],
    OutputLevel=INFO,
)
