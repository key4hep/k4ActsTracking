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

parser.add_argument("--detector", default="ALLEGRO_o1_v04", choices=["ALLEGRO_o1_v04", "ALLEGRO_o2_v01"])
parser.add_argument("--ctConfig", default="steps", choices=["steps", "fccconfig"])
parser.add_argument("--output", default="ConformalSiTracksSteps", help="Name of the output track collection")
parser.add_argument("--wrapperCellAngle", type=float, default=0.1)
parser.add_argument("--wrapperMaxDistance", type=float, default=0.05)
parser.add_argument("--wrapperChi2", type=float, default=2000)
parser.add_argument("--compact", default=None,
                    help="Compact file of a geometry variant (default: $K4GEO/FCCee/ALLEGRO/compact/<detector>/<detector>.xml); "
                         "must describe the same detector type as --detector")
opts = parser.parse_known_args()[0]

geoservice = GeoSvc("GeoSvc")
geoservice.detectors = [opts.compact or os.path.join(os.environ["K4GEO"], "FCCee/ALLEGRO/compact",
                                                     opts.detector, opts.detector + ".xml")]
geoservice.OutputLevel = INFO

io_svc = IOSvc("IOSvc")

ApplicationMgr(
    TopAlg=[conformal_tracking(output=opts.output, config=opts.ctConfig, wrapper_cell_angle=opts.wrapperCellAngle,
                               wrapper_max_distance=opts.wrapperMaxDistance, wrapper_chi2=opts.wrapperChi2)],
    EvtSel="NONE",
    EvtMax=-1,
    ExtSvc=[geoservice, EventDataSvc("EventDataSvc")],
    OutputLevel=INFO,
)
