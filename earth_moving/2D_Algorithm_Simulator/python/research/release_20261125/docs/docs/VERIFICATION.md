# Release verification — 25 November 2026

## Python edition

The tests ran from the staged `python/` distribution that is published here,
not from a development-only copy. All **65 tests passed**. The full original
55-object editor smoke test and the added real-worker analysis smoke test also
passed from that folder.

Coverage includes route-length caps/defaults, preserved saved values, cell-contact
pickup, source/hull selection, material conservation and merging, fresh-state
rebuilds, independent tiny-scene oracle checks for both distance objectives,
Hybrid/Annealing/Bound behavior, CLI comparison, shared UI settings, save/load,
snapshot isolation, cancellation and read-only heat replay.

## Windows executable

The current sources were rebuilt into a Windows x64 one-folder application with
Python 3.10.21 and PyInstaller 6.22.3. The app was copied to a different directory
containing spaces. Its self-test ran with Python/Conda environment variables
removed and PATH restricted to Windows System32. All checked Python extension
and planner modules loaded from the bundle.

The executable passed both the 55-object editor test and a real owned analysis
worker test. That test verifies narrow/all and narrow/hull use target actions
only, wide/all and wide/hull use highway actions, every sequence fully delivers,
the default cap is 1.25, and heat replay works without replanning.

The final release check compares the bundled source hashes against the Python
edition, checks both file manifests, and checks for oversized regular Git files.
See [standalone verification](../validation/standalone_20261125.json),
[release verification](../validation/RELEASE_VERIFICATION.json),
[BUILD_INFO](../exe/BUILD_INFO.json), [binary file manifest](../exe/FILE_MANIFEST.json)
and [source manifest](../python/SOURCE_MANIFEST.json).

## Scope of the checks

These are software/model checks on the development Windows machine. A separate
clean Windows PC/VM and native visible-window check were not part of this release
run. No claim of calibrated soil physics, general algorithm superiority or
full-scene global optimality follows from them. Tiny proven-optimal test cases
verify the restricted planner-action model, not arbitrary physical trajectories.

User saves, logs and unrelated experiment archives are excluded. Historical
verification records remain dated and are not presented as current tests.
