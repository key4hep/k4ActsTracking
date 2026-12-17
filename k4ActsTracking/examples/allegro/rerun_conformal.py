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
# Re-run only ConformalTracking on an output of digi_conformal.py, writing the silicon tracks into
# a new collection (the input file already contains ConformalSiTracks).
#
# Usage:
#   k4run rerun_conformal.py --detector ALLEGRO_o1_v04 --ctConfig steps --output ConformalSiTracksSteps \
#         --IOSvc.Input digi.root --IOSvc.Output digi_ct.root
#

import os
import sys

from Gaudi.Configuration import INFO
from Configurables import EventDataSvc, GeoSvc
from k4FWCore import ApplicationMgr, IOSvc
from k4FWCore.parseArgs import parser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from conformal_tracking import conformal_tracking  # noqa: E402

parser.add_argument(
    "--detector", default="ALLEGRO_o1_v04", choices=["ALLEGRO_o1_v04", "ALLEGRO_o2_v01"]
)
parser.add_argument("--ctConfig", default="steps", choices=["steps", "fccconfig"])
parser.add_argument(
    "--output", default="ConformalSiTracksSteps", help="Name of the output track collection"
)
parser.add_argument("--wrapperCellAngle", type=float, default=0.1)
parser.add_argument("--wrapperMaxDistance", type=float, default=0.05)
parser.add_argument("--wrapperChi2", type=float, default=2000)
parser.add_argument(
    "--compact",
    default=None,
    help="Compact file of a geometry variant (default: $K4GEO/FCCee/ALLEGRO/compact/<detector>/<detector>.xml); "
    "must describe the same detector type as --detector",
)
opts = parser.parse_known_args()[0]

geoservice = GeoSvc("GeoSvc")
geoservice.detectors = [
    opts.compact
    or os.path.join(
        os.environ["K4GEO"], "FCCee/ALLEGRO/compact", opts.detector, opts.detector + ".xml"
    )
]
geoservice.OutputLevel = INFO

io_svc = IOSvc("IOSvc")

ApplicationMgr(
    TopAlg=[
        conformal_tracking(
            output=opts.output,
            config=opts.ctConfig,
            wrapper_cell_angle=opts.wrapperCellAngle,
            wrapper_max_distance=opts.wrapperMaxDistance,
            wrapper_chi2=opts.wrapperChi2,
        )
    ],
    EvtSel="NONE",
    EvtMax=-1,
    ExtSvc=[geoservice, EventDataSvc("EventDataSvc")],
    OutputLevel=INFO,
)
