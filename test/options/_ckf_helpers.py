#!/usr/bin/env python3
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

import os
import sys
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

from Gaudi.Configuration import INFO
from Gaudi.Configurables import (
    ActsGeoSvc,
    CKFTrackingAlg,
    CollectionMerger,
    EventDataSvc,
    GeoSvc,
    GreedyAmbiguityResolutionAlg,
    SplitTrackRemovalAlg,
    TelescopeCKFTrackingAlg,
    UnusedHitsAlg,
)
from k4FWCore.parseArgs import parser


def _get_compact_file():
    parser.add_argument(
        "--compactFile",
        help="The geometry compact file to use for reconstruction",
        type=str,
        required=True,
    )
    args = parser.parse_known_args()[0]
    return args.compactFile


def _get_material_map_file():
    parser.add_argument(
        "--materialMapFile",
        help="ACTS material map (.json/.cbor/.root) to decorate the tracking "
        "geometry with. Without it the geometry carries only the proto-material "
        "placeholders that the material mapping projects onto, i.e. tracking "
        "sees no passive material.",
        type=str,
        default="",
    )
    args = parser.parse_known_args()[0]
    return args.materialMapFile


def make_services(use_dd4hep_field=False):
    """Configure all the necessary services (including getting the geometry from
    the command line geometry).

    Set use_dd4hep_field=True to make ACTS use the real, position-dependent
    DD4hep field (needed for localized fields such as the LUXE dipole). The
    default keeps the constant-field behaviour used by the collider clients.
    """
    compact_file = _get_compact_file()
    return [
        GeoSvc("GeoSvc", detectors=[compact_file], EnableGeant4Geo=False),
        ActsGeoSvc(
            "ActsGeoSvc",
            UseDD4hepBField=use_dd4hep_field,
            MaterialMapFile=_get_material_map_file(),
        ),
        EventDataSvc("EventDataSvc"),
    ]


def make_hit_mergers(
    hit_collections,
    relation_collections,
    hits_output="AllTrackerHits",
    relations_output="AllTrackerHitRelations",
):
    """Configure the hit (and relation) mergers"""
    hit_merger = CollectionMerger(
        "MergeHits",
        InputCollections=hit_collections,
        OutputCollection=hits_output,
    )
    hit_rel_merger = CollectionMerger(
        "MergeHitRelations",
        InputCollections=relation_collections,
        OutputCollection=relations_output,
    )
    return hit_merger, hit_rel_merger


def make_ckf_tracking(
    hit_merger,
    hit_rel_merger,
    seeding_cellids,
    **ckf_args,
):
    """Configure the CKFTrackingAlg such that it does **some** tracking

    Additional CKFTrackingAlg properties can be passed as keyword arguments.

    NOTE: This is really just an example on how to configure it for some
    technical tests! This will not work for any meaningful tracking!
    """

    props = dict(
        RunCKF=True,
        CKF_Chi2CutOff=10,
        SeedFinding_RMax=150,
        SeedFinding_MinPt=500,
        SeedFinding_ImpactMax=3,
        CKF_NumMeasurementsCutOff=1,
        SeedFinding_SigmaScattering=50,
        SeedFinding_CollisionRegion=6,
        SeedFinding_RadLengthPerSeed=0.1,
        SeedingSensorsCellIDs=seeding_cellids,
        OutputTrackCollection="CKFTracks",
        OutputSeedCollection="CKFTrackSeeds",
        InputTrackerHitCollection=hit_merger.OutputCollection,
        InputTrackerHitRelationCollection=hit_rel_merger.OutputCollection,
        OutputLevel=INFO,
    )
    props.update(ckf_args)
    return CKFTrackingAlg("CKFTracking", **props)


@dataclass(frozen=True)
class CKFPass:
    """One CKFTrackingAlg pass of make_multipass_tracking."""

    name: str  # suffix of the names of the pass' algorithms and collections
    seeding_cellids: tuple[str, ...]  # SeedingSensorsCellIDs
    settings: Mapping[str, Any] = field(default_factory=dict)  # overrides of the common settings

    def __post_init__(self):
        if not self.name.isidentifier():
            raise ValueError(f"CKFPass name {self.name!r} is not an identifier")
        if isinstance(self.seeding_cellids, str) or not self.seeding_cellids:
            raise ValueError(
                f"CKFPass {self.name}: seeding_cellids must be a non-empty sequence of strings"
            )
        object.__setattr__(self, "seeding_cellids", tuple(self.seeding_cellids))


# CKFTrackingAlg properties that make_multipass_tracking sets for every pass
_WIRED_CKF_PROPERTIES = frozenset(
    {
        "SeedingSensorsCellIDs",
        "InputTrackerHitCollection",
        "InputTrackerHitRelationCollection",
        "OutputTrackCollection",
        "OutputSeedCollection",
    }
)


def make_multipass_tracking(
    hit_merger,
    hit_rel_merger,
    *,
    passes,
    common,
    ambiguity,
    split_max_chi2,
    output="CKFTracks",
):
    """Configure several CKFTrackingAlg passes that together fill one track collection.

    passes: the CKFPass list, in the order the passes run; the settings of a pass override
    common. Each pass runs CKF -> GreedyAmbiguityResolutionAlg (configured by ambiguity). Every
    pass after the first only sees the hits not used by the tracks kept so far, and drops tracks
    that are pieces of those (SplitTrackRemovalAlg, MaxChi2 = split_max_chi2). The kept tracks of
    all passes are merged and resolved once more into output.

    Returns the algorithms in execution order.
    """
    if not passes:
        raise ValueError("make_multipass_tracking needs at least one pass")
    names = [p.name for p in passes]
    if len(set(names)) != len(names):
        raise ValueError(f"CKFPass names must be unique, got {names}")
    for what, props in [("common", common)] + [(p.name, p.settings) for p in passes]:
        wired = _WIRED_CKF_PROPERTIES.intersection(props)
        if wired:
            raise ValueError(f"{what}: {sorted(wired)} are set by make_multipass_tracking")

    algs = []
    kept = []
    hits = hit_merger.OutputCollection
    for i, ckf_pass in enumerate(passes):
        name = ckf_pass.name
        if i > 0:
            # The hits left by the previous pass, without those of its kept tracks
            algs.append(
                UnusedHitsAlg(
                    f"UnusedHits{name}",
                    InputTrackerHitCollection=hits,
                    InputTrackCollections=[kept[-1]],
                    OutputTrackerHitCollection=f"UnusedHits{name}",
                )
            )
            hits = f"UnusedHits{name}"
        algs.append(
            CKFTrackingAlg(
                f"CKFTracking{name}",
                **{**common, **ckf_pass.settings},
                SeedingSensorsCellIDs=list(ckf_pass.seeding_cellids),
                InputTrackerHitCollection=hits,
                InputTrackerHitRelationCollection=hit_rel_merger.OutputCollection,
                OutputTrackCollection=f"CKFTracks{name}",
                OutputSeedCollection=f"CKFTrackSeeds{name}",
            )
        )
        algs.append(
            GreedyAmbiguityResolutionAlg(
                f"AmbiguityResolution{name}",
                InputTrackCollectionName=[f"CKFTracks{name}"],
                OutputTrackCollectionName=[f"CKFTracks{name}Resolved"],
                **ambiguity,
            )
        )
        if i == 0:
            kept.append(f"CKFTracks{name}Resolved")
            continue
        algs.append(
            SplitTrackRemovalAlg(
                f"SplitTrackRemoval{name}",
                InputTrackCollection=f"CKFTracks{name}Resolved",
                KeptTrackCollections=list(kept),
                OutputTrackCollection=f"CKFTracks{name}Kept",
                MaxChi2=split_max_chi2,
            )
        )
        kept.append(f"CKFTracks{name}Kept")

    algs.append(
        CollectionMerger(
            "MergeTracks", InputCollections=list(kept), OutputCollection=f"{output}All"
        )
    )
    algs.append(
        GreedyAmbiguityResolutionAlg(
            "AmbiguityResolution",
            InputTrackCollectionName=[f"{output}All"],
            OutputTrackCollectionName=[output],
            **ambiguity,
        )
    )
    return algs


def make_telescope_ckf_tracking(
    hit_merger,
    hit_rel_merger,
    seeding_cellids,
    layer_z_tolerance=20.0,
    collinearity_cut=2.0,
    nominal_momentum=5.0,
    reference_z=0.0,
    constrain_momentum=True,
    **ckf_args,
):
    """Configure the TelescopeCKFTrackingAlg (straight-line telescope seeding).

    For field-free planar geometries (e.g. LUXE), where the collider helix
    seeder of CKFTrackingAlg finds nothing. Uses the same CKF settings and
    collection names as make_ckf_tracking and exposes the telescope-specific
    knobs as named arguments. Additional TelescopeCKFTrackingAlg properties can
    be passed as keyword arguments.

    Parameters
    ----------
    layer_z_tolerance : float
        Max |dz| [mm] between space points assigned to the same layer.
    collinearity_cut : float
        Max transverse distance [mm] of the middle hit from the bottom-top line.
    nominal_momentum : float
        Nominal seed momentum [GeV] for the field-free straight-line seeds.
    reference_z : float
        z [mm] of the beam-perpendicular plane the fitted tracks are
        extrapolated to for the AtIP state (replaces the beamline perigee,
        which is unreachable for beam-parallel tracks).
    constrain_momentum : bool
        Determine each track's otherwise-unconstrained q/p from the requirement
        that it originates at the target (the reference_z plane centre), so the
        field-aware back-extrapolation lands on the target and the reconstructed
        momentum matches the dipole deflection. On by default; set False to keep
        the seed's nominal momentum. Requires the real DD4hep field (see
        make_services(use_dd4hep_field=True)). The companion option
        MomentumReportZ (the in-magnet plane where a momentum-carrying track
        state is added) can be passed through **ckf_args.
    """

    props = dict(
        RunCKF=True,
        CKF_Chi2CutOff=10,
        CKF_NumMeasurementsCutOff=1,
        LayerZTolerance=layer_z_tolerance,
        CollinearityCut=collinearity_cut,
        NominalMomentum=nominal_momentum,
        ReferenceZ=reference_z,
        ConstrainMomentum=constrain_momentum,
        SeedingSensorsCellIDs=seeding_cellids,
        OutputTrackCollection="CKFTracks",
        OutputSeedCollection="CKFTrackSeeds",
        InputTrackerHitCollection=hit_merger.OutputCollection,
        InputTrackerHitRelationCollection=hit_rel_merger.OutputCollection,
        OutputLevel=INFO,
    )
    props.update(ckf_args)
    return TelescopeCKFTrackingAlg("CKFTracking", **props)
