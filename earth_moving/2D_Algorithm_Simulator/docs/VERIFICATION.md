# Release verification — 28 November 2026

## Python edition

The published source distribution is checked from its own staged `python/`
directory. The suite contains **85 tests**. The full original 55-pebble editor
smoke test and the real-worker/latest-features smoke test also run from that folder.

Coverage includes route caps/defaults, source/hull eligibility, corner-contact and
waypoint pickup, material conservation, staged/spilled source creation, fresh-state
rebuilds, exact independent tiny-scene oracles for both objectives and all fee
modes, zero-fee compatibility, arrival-position dominance with approach fees,
Hybrid/Annealing/Bound, CLI comparisons, shared UI controls, save/load, snapshots,
cancellation, fee phase accounting, tamper rejection and read-only heat replay.

## Windows executable

The current sources are built into a Windows x64 one-folder application. The app
is copied to a different directory containing spaces, then self-tested with
Python/Conda environment variables removed and PATH restricted to Windows System32.
Checked extension/planner modules must load from the bundle.

The executable checks the original editor, real owned analysis workers, narrow
target-only and wide highway profiles, hull variants, full deliveries, default
highway cap 1.25 and state-matched heat replay. New release checks exercise clear
and seeded deployment, fixed-extent regridding, all seven shapes, pickup toggles,
setup-fee controls, six independent spillage-enabled score comparisons, geometry/
score validation and replay of actual nonzero deposits.

The release check compares bundled source hashes against staged Python files,
checks file manifests and Git regular-file sizes, and confirms scope is limited
to `earth_moving/2D_Algorithm_Simulator`.

See [standalone verification](../validation/standalone_20261128.json),
[release verification](../validation/RELEASE_VERIFICATION.json),
[BUILD_INFO](../exe/BUILD_INFO.json), [binary manifest](../exe/FILE_MANIFEST.json)
and [source manifest](../python/SOURCE_MANIFEST.json).

## Scope and limits

These are software/model checks on the development Windows machine, with
headless Pygame screenshots inspected for control/replay layout. A separate clean
PC/VM and native visible-window test are not part of this release run. Checks do
not prove calibrated soil/spillage physics, general superiority or full-scene
global optimality. Tiny exact cases verify the restricted planner-action model.

User saves, runtime logs and unrelated research archives are excluded from the
distribution. Earlier release evidence remains dated and is not presented as
current validation. The machine-readable records report the executed results.
