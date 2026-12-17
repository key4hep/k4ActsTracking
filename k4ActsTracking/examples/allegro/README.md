<!--
Copyright (c) 2014-2024 Key4hep-Project.

This file is part of Key4hep.
See https://key4hep.github.io/key4hep-doc/ for further info.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
-->
# Extending silicon tracks into the ALLEGRO gas tracker

Oliver Kortner and Julia Okfen (Max Planck Institute for Physics) developed
these algorithms and steering files for *Extending silicon tracks into the
ALLEGRO gas tracker with ACTS*, presented on 10 December 2026. Their README
acknowledges support from Claude Code. The source is the 6 December snapshot
`ALLEGROTracking_20261206.tar.gz` (SHA-256
`2234350a5cc988e55e3c65e9cab25d64e490e867648249515649a1bdf6aa4dad`).
The original study used ACTS 44.3 and k4geo v00-27.

This example preserves their Kalman filter as a reference for comparisons
with other ways of resolving left/right ambiguity, including a future
deterministic annealing filter (DAF).

## Run a small DCH sample

Follow the [build and environment instructions](../../../README.md#building).
The example also uses k4geo, ddsim, k4RecTracker (`WireTrackerDigi_v01`)
and k4Reco (`ConformalTracking` and `conformal_tracking_utils`).
Run from the repository root. For nightlies that install the Gaudi component
database under `lib/gaudi-plugins`, also expose the local plugins and Python
configuration before running `k4run`.

```sh
export GAUDI_PLUGIN_PATH="$PWD/install/lib/gaudi-plugins:$GAUDI_PLUGIN_PATH"
pyver=$(python -c 'import sys; print("%d.%d" % sys.version_info[:2])')
export PYTHONPATH="$PWD/install/lib/python$pyver/site-packages:$PYTHONPATH"
```

Keep the low-energy gas hits with `edep0`.

```sh
opts=k4ActsTracking/examples/allegro
det=ALLEGRO_o1_v04
ddsim --compactFile "$K4GEO/FCCee/ALLEGRO/compact/$det/$det.xml" \
  --enableGun --gun.particle mu- --gun.momentumMin '5*GeV' --gun.momentumMax '5*GeV' \
  --gun.distribution uniform --gun.thetaMin '90*deg' --gun.thetaMax '90*deg' \
  --filter.tracker edep0 --random.seed 1 -N 3 --outputFile sim.edm4hep.root
k4run "$opts/digi_conformal.py" --detector "$det" \
  --IOSvc.Input sim.edm4hep.root --IOSvc.Output digi.root
k4run "$opts/reco_wire.py" --detector "$det" --siTracks ConformalSiTracks \
  --wireDigis truth --recoverSi --IOSvc.Input digi.root --IOSvc.Output reco.root
```

Use `ALLEGRO_o2_v01` throughout for the straw tube tracker (STT).
The steering defaults to `--wireDigis truth`. This runs
`SenseWireHitTruthSmearing`, which estimates the closest approach using
simulation hits and smears the radius with a 100 µm Gaussian. The fit still
chooses the side unless explicitly given `--truthLeftRight` for diagnostics.
Use `--wireDigis digi` to use the digitiser radii directly. For an ideal
silicon reference, `--siTracks truth` runs `TruthSiTracks`.

## What to compare

`WireTrackExtension` writes the silicon refit to `SiRefitTracks` and the
combined fit to `SiWireTracks`. It associates wire hits sequentially,
initially giving ambiguous hits a zero signed radius with increased variance.
It then iterates the combined fit and hit assignment. The optional
`--recoverSi` step searches for missed silicon hits.

The fit uses per-hit surfaces and an ordered ACTS DirectNavigator sequence.
The material settings in `reco_wire.py` come from the authors' material scans
at η = 0. Bulk gas tracker material in the combined fit depends on the
associated hits. The original study used single muons without beam background.
For comparisons, keep the input events, truth switches, material and silicon
recovery settings fixed and check track yields as well as momentum resolution.
