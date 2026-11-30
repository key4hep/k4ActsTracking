#!/usr/bin/env python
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

# Compare a CKF run with SeedDeduplication against the same run without it.
# Both must use NumThreads = 1, so deduplication spans the whole event.
#
# Deduplication only skips the CKF for some seeds, and the CKF from one seed
# does not depend on any other, so per event:
#   - the deduplicated seeds are the baseline seeds with some removed, in the
#     same order (skipped seeds are not written to the seed collection),
#   - the deduplicated tracks are the baseline tracks with some removed, in the
#     same order (same hits, ndf and chi2),
# and over all events at least one seed and one track are removed (unless
# --allowNoRemoval).
import argparse
import math

from podio.reading import get_reader

parser = argparse.ArgumentParser(
    description="Check the SeedDeduplication CKF output against a baseline"
)
parser.add_argument("baseline", help="CKF output without SeedDeduplication")
parser.add_argument("dedup", help="CKF output with SeedDeduplication")
parser.add_argument("--tracks", default="CKFTracks", help="Track collection")
parser.add_argument("--seeds", default="CKFTrackSeeds", help="Seed collection")
parser.add_argument(
    "--allowNoRemoval", action="store_true", help="Pass even if deduplication removed no track"
)
args = parser.parse_args()


def hit_keys(track):
    return tuple(
        (h.getObjectID().collectionID, h.getObjectID().index) for h in track.getTrackerHits()
    )


def summary(track):
    return hit_keys(track), track.getNdf(), track.getChi2()


def same(a, b):
    return a[0] == b[0] and a[1] == b[1] and math.isclose(a[2], b[2], rel_tol=1e-9, abs_tol=1e-9)


def check_ordered_subset(base, dedup, match, what, event):
    """Each deduplicated entry must be the next matching baseline entry."""
    assert len(dedup) <= len(base), (
        f"event {event}: {len(dedup)} {what} with deduplication, {len(base)} without"
    )
    j = 0
    for k, item in enumerate(dedup):
        while j < len(base) and not match(base[j], item):
            j += 1
        assert j < len(base), (
            f"event {event}: deduplicated {what} entry {k} is not in the baseline in order"
        )
        j += 1


base_frames = get_reader(args.baseline).get("events")
dedup_frames = get_reader(args.dedup).get("events")
assert len(base_frames) == len(dedup_frames), (
    f"{len(base_frames)} baseline events, {len(dedup_frames)} with deduplication"
)

n_base_seeds = n_dedup_seeds = n_base = n_dedup = 0
for i, (base, dedup) in enumerate(zip(base_frames, dedup_frames)):
    base_seeds = [hit_keys(s) for s in base.get(args.seeds)]
    dedup_seeds = [hit_keys(s) for s in dedup.get(args.seeds)]
    n_base_seeds += len(base_seeds)
    n_dedup_seeds += len(dedup_seeds)
    check_ordered_subset(base_seeds, dedup_seeds, lambda a, b: a == b, "seeds", i)

    base_tracks = [summary(t) for t in base.get(args.tracks)]
    dedup_tracks = [summary(t) for t in dedup.get(args.tracks)]
    n_base += len(base_tracks)
    n_dedup += len(dedup_tracks)
    check_ordered_subset(base_tracks, dedup_tracks, same, "tracks", i)

print(
    f"seeds: {n_base_seeds} without deduplication, {n_dedup_seeds} with; "
    f"tracks: {n_base} without, {n_dedup} with"
)
assert n_base > 0, "No baseline tracks"
assert args.allowNoRemoval or n_dedup_seeds < n_base_seeds, "Seed deduplication removed no seed"
assert args.allowNoRemoval or n_dedup < n_base, "Seed deduplication removed no track"
