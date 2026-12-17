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
# Extension of the ConformalTracking silicon tracks into the wire tracker (DCH or STT) with ACTS.
# Input: output of digi_conformal.py (same --detector).
#
# Usage:
#   k4run reco_wire.py --detector ALLEGRO_o1_v04 --IOSvc.Input digi.root --IOSvc.Output reco.root
#        [--wireDigis truth|digi] [--useAlongWire]
#

import os

from Gaudi.Configuration import INFO
from Configurables import (
    EventDataSvc,
    GeoSvc,
    SenseWireHitTruthSmearing,
    TruthSiTracks,
    WireTrackExtension,
)
from k4FWCore import ApplicationMgr, IOSvc
from k4FWCore.parseArgs import parser

parser.add_argument(
    "--detector",
    default="ALLEGRO_o1_v04",
    choices=["ALLEGRO_o1_v04", "ALLEGRO_o2_v01"],
    help="ALLEGRO_o1_v04: drift chamber, ALLEGRO_o2_v01: straw tube tracker",
)
parser.add_argument(
    "--wireDigis",
    default="truth",
    choices=["truth", "digi"],
    help="truth: drift radius = true closest approach + Gauss; digi: WireTrackerDigi_v01 as is",
)
parser.add_argument(
    "--driftResolution",
    type=float,
    default=0.1,
    help="Drift-radius resolution for --wireDigis truth [mm]",
)
parser.add_argument(
    "--siTracks",
    default="ConformalSiTracks",
    help="Input silicon track collection; 'truth': ideal silicon pattern recognition (TruthSiTracks)",
)
parser.add_argument(
    "--useAlongWire",
    action="store_true",
    help="2D wire measurements (+ coordinate along the wire)",
)
parser.add_argument(
    "--truthLeftRight",
    action="store_true",
    help="Diagnostics: left/right from the truth (only with --wireDigis truth)",
)
parser.add_argument(
    "--recoverSi",
    action="store_true",
    help="After the combined fit, search for silicon hits missed by the silicon pattern recognition",
)
parser.add_argument(
    "--noEnergyLoss", action="store_true", help="Switch off energy loss in the fits"
)
parser.add_argument(
    "--noMultipleScattering",
    action="store_true",
    help="Switch off multiple scattering in the fits",
)
parser.add_argument(
    "--sttXOverX0",
    type=float,
    default=0.0100,
    help="STT material per track at eta = 0 (walls, wires, gas, air); 12 um Mylar walls: 0.0100, "
    "8 um: 0.0077 (Mylar 0.70 %% -> 0.47 %%, g4MaterialScan)",
)
parser.add_argument(
    "--particle",
    default="muon",
    choices=["muon", "pion", "kaon", "proton", "electron"],
    help="Mass hypothesis of the fits (multiple scattering, energy loss)",
)
parser.add_argument(
    "--firstPassOnly",
    action="store_true",
    help="Truth wire digis: drop hits after the first turn of the generated particle (loopers)",
)
parser.add_argument(
    "--compact",
    default=None,
    help="Compact file of a geometry variant (default: $K4GEO/FCCee/ALLEGRO/compact/<detector>/<detector>.xml); "
    "must describe the same detector type as --detector",
)
opts = parser.parse_known_args()[0]

wire = "DCH" if opts.detector == "ALLEGRO_o1_v04" else "STT"

# Passive material as cylinders (radius [mm], half length [mm], x/X0 at normal incidence), from
# g4MaterialScan at eta = 0 averaged over three phi values (test_data/material), silicon sensors
# excluded (their material is put on the measurement planes).
common_inner = [
    (11.0, 500.0, 0.0095),  # beam pipe: gold coating, AlBeMet, cooling
    (25.0, 300.0, 0.0058),  # inner vertex supports
    (130.0, 600.0, 0.0057),  # outer vertex barrel layer 1: support and water cooling
    (310.0, 800.0, 0.0059),  # outer vertex barrel layer 2: support and water cooling
]
# silicon wrapper: double-sided modules at r ~ 2.05 m, per side Al 0.1 mm + Kapton 0.3 mm + glue + Si 50 um
# + carbon fibre 0.7 mm = 0.49 % X0 (g4MaterialScan); put on the measurement planes (ModuleXOverX0),
# the DD4hep surfaces only carry the 50 um silicon
wrapper_support = []
wrapper_module_x0 = 0.0049
# The bulk material of the wire tracker goes onto the wire surfaces (x/X0 per measured layer):
#   DCH: 0.11 % gas (scan) + ~0.13 % wires (wire cross sections) over 112 layers
#   STT: 1.0 % (Mylar walls, Al coating, wires, He) over ~66 measured layers per track
if wire == "DCH":
    passive = (
        common_inner + [(350.0, 2750.0, 0.0007), (2005.0, 3000.0, 0.0101)] + wrapper_support
    )  # walls
    wire_layer_x0 = 0.0024 / 112
    bulk = [
        (410.0 + i * (1940.0 - 410.0) / 13, 2750.0, 0.0024 / 14) for i in range(14)
    ]  # silicon-only fit
else:
    passive = common_inner + [(390.0, 2750.0, 0.0002)] + wrapper_support  # inner wall
    wire_layer_x0 = opts.sttXOverX0 / 66
    bulk = [
        (420.0 + i * (1880.0 - 420.0) / 7, 2750.0, opts.sttXOverX0 / 8) for i in range(8)
    ]  # silicon-only fit

geoservice = GeoSvc("GeoSvc")
geoservice.detectors = [
    opts.compact
    or os.path.join(
        os.environ["K4GEO"], "FCCee/ALLEGRO/compact", opts.detector, opts.detector + ".xml"
    )
]
geoservice.OutputLevel = INFO

io_svc = IOSvc("IOSvc")

algs = []
siTracks = opts.siTracks
if siTracks == "truth":
    algs.append(TruthSiTracks("TruthSiTracks", OutputTracks=["TruthSiTracks"]))
    siTracks = "TruthSiTracks"
wireHits = f"{wire}Digis"
if opts.wireDigis == "truth":
    truthDigis = SenseWireHitTruthSmearing(
        "SenseWireHitTruthSmearing",
        InputHits=[f"{wire}Digis"],
        InputLinks=[f"{wire}DigisSimLinks"],
        OutputHits=[f"{wire}TruthDigis"],
        OutputLinks=[f"{wire}TruthDigisSimLinks"],
        Resolution_mm=opts.driftResolution,
        CutAfterFirstTurn=opts.firstPassOnly,
    )
    algs.append(truthDigis)
    wireHits = f"{wire}TruthDigis"

extension = WireTrackExtension(
    "WireTrackExtension",
    InputSiTracks=[siTracks],
    InputWireHits=[wireHits],
    OutputSiTracks=["SiRefitTracks"],
    OutputTracks=["SiWireTracks"],
    UseAlongWireCoordinate=opts.useAlongWire,
    UseTruthLeftRight=opts.truthLeftRight,
    # bulk material per mm for the multiple scattering in the sequential filter (see passive below)
    BulkXOverX0PerMm=0.0024 / 1600.0 if wire == "DCH" else opts.sttXOverX0 / 1500.0,
    RecoverSiliconHits=opts.recoverSi,
    ParticleHypothesis=opts.particle,
    EnergyLoss=not opts.noEnergyLoss,
    MultipleScattering=not opts.noMultipleScattering,
    WireLayerXOverX0=wire_layer_x0,
    ModuleXOverX0Systems=[23, 24],  # DetID_SiWr_Barrel, DetID_SiWr_Disks
    ModuleXOverX0=[wrapper_module_x0, wrapper_module_x0],
    PassiveRadii=[p[0] for p in passive],
    PassiveHalfLengths=[p[1] for p in passive],
    PassiveXOverX0=[p[2] for p in passive],
    BulkRadii=[b[0] for b in bulk],
    BulkHalfLengths=[b[1] for b in bulk],
    BulkXOverX0=[b[2] for b in bulk],
    OutputLevel=INFO,
)
algs.append(extension)

ApplicationMgr(
    TopAlg=algs,
    EvtSel="NONE",
    EvtMax=-1,
    ExtSvc=[geoservice, EventDataSvc("EventDataSvc")],
    OutputLevel=INFO,
)
