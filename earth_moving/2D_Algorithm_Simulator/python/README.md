# Python simulator — 28 November 2026

Verified with **Python 3.10.21**. Install pinned dependencies from this folder:

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Double-click **Start simulator.cmd**. It uses this folder's `.venv` if present,
otherwise `python` on PATH. It opens the same prepared 55-pebble scene as the
Windows edition. The editor/demo launchers are portable too.

Without the launcher:

```powershell
.\.venv\Scripts\python.exe thesis/scripts/interactive_scenario.py --scenario thesis/seminar/scenarios/seminar_live_55.json
```

Open Deployment for seeded placement, grid resolution and target shapes. In
Parameters, switch among Paths / visibility, Heat / spillage and Pickup / action
costs. Open Analyze, select Compare Wide and optional Hull comparison, then
press Analyze. Narrow remains target-only. Every selected arm has its own replay.

See the [main README](../README.md), [analysis guide](../docs/ANALYSIS_AND_HIGHWAYS.md),
[controls guide](../docs/PARAMETERS.md) and offline F1/F2 guides. User saves go to
`thesis/seminar/interactive_saved`; they are not included in the distribution.

## Verification

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s thesis/scripts -p "test_*.py"
.\.venv\Scripts\python.exe thesis/scripts/interactive_scenario.py --self-test --test-output self_test_output
```

Use a fresh output folder for later smoke tests. The suite contains **85 tests**.
Self-test checks the original editor/action/save behavior, the child analysis
worker, narrow/wide/hull profiles, state-matched heat replay, deployment, all
seven target shapes, pickup toggles, setup fees, six-way spillage-enabled scoring,
and an actual nonzero-spill replay. The focused worker/features version is
`--analysis-self-test --test-output another_fresh_output`.

The separately included legacy selective-regression script writes its historical
validation file; preserve that record before running it. It is not invoked above.
Historical evidence stays dated and does not replace current release checks.

## Command-line analysis

```powershell
.\.venv\Scripts\python.exe thesis/scripts/sequence_analysis.py --scenario thesis/seminar/scenarios/original_demo_55.json --start 0.5 0.5 --routes target_highway --compare-wide --compare-hull --search-mode hybrid --seconds 30 --output analysis_result.json
```

Choose a new output filename to preserve prior results. `--compare-wide` includes
both wide route families; otherwise `--routes` selects the wide arm's routes.
Narrow always uses target actions. The CLI explicit-angle profiles are separate
from the UI shared dynamic-visibility settings; see `--help`. Spillage,
`pickup_mode`, `world_size` and `action_penalties` come from the scenario JSON.

## Rebuild the Windows bundle

On Windows:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-build.txt
.\.venv\Scripts\python.exe thesis/scripts/build_standalone_windows.py --release-date 2026-11-28
```

Output: `build/standalone_windows_20261128/dist/2D Algorithm Simulator`. If that
destination already contains an app, supply a fresh `--build-dir` to preserve it.
Keep the entire output folder together when distributing it.

The dated maintenance folder `research/release_20261128` includes release docs and
the relocated-bundle verification script/record. Publishing preparation supports
`--release-record` and changes only the simulator distribution, never commits or pushes.
