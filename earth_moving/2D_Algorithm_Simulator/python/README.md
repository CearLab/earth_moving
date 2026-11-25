# Python simulator — 25 November 2026

Verified with **Python 3.10.21**. Install the pinned dependencies from this folder:

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Double-click **Start simulator.cmd**. It uses this folder's `.venv` if present,
otherwise `python` on PATH. It opens the same prepared 55-object scene as the
standalone edition. The seminar editor/demo launchers are portable too.

Without the launcher:

```powershell
.\.venv\Scripts\python.exe thesis/scripts/interactive_scenario.py --scenario thesis/seminar/scenarios/seminar_live_55.json
```

Open Analyze and select **Wide + Hwy** or **Target only**, then press Analyze.
Narrow is target-only in either mode. Shared parameters, defaults, bounds and
replay are described in the [main README](../README.md),
[analysis guide](../docs/ANALYSIS_AND_HIGHWAYS.md) and
[parameter guide](../docs/PARAMETERS.md). F1/F2 open offline app guides.
User saves go to `thesis/seminar/interactive_saved` and are not included here.

## Verification

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s thesis/scripts -p "test_*.py"
.\.venv\Scripts\python.exe thesis/scripts/interactive_scenario.py --self-test --test-output self_test_output
```

Use a fresh output folder for later smoke tests. Self-test covers the original
scene/editor behavior and a real owned analysis worker with four comparison
variants, defaults and heat replay. The focused version is
`--analysis-self-test --test-output another_fresh_output`.

The separately included legacy selective-regression script writes its historical
validation file: preserve that record before running it. It is not invoked by
the commands above. Historical evidence is dated and does not replace current
release checks.

## Offline command-line analysis

```powershell
.\.venv\Scripts\python.exe thesis/scripts/sequence_analysis.py --scenario thesis/seminar/scenarios/original_demo_55.json --start 0.5 0.5 --routes target_highway --search-mode hybrid --seconds 30 --compare-hull --output analysis_result.json
```

Choose a new output filename to retain previous results. `--routes target_highway`
enables transfers for Wide; Narrow remains target-only. `--routes target` gives
target-only actions to both. Actual per-method modes are saved in the result.
The CLI's explicit-angle profiles are separate from the UI's shared dynamic
scene visibility settings; `--help` lists angle, objective, seed and work limits.

## Rebuild the Windows bundle

On Windows, install `requirements-build.txt`, then run:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-build.txt
.\.venv\Scripts\python.exe thesis/scripts/build_standalone_windows.py --release-date 2026-11-25
```

The output is `build/standalone_windows_20261125/dist/2D Algorithm Simulator`.
Use a fresh `--build-dir` to avoid overwriting an earlier build. Bundle size and
binary hashes can vary with the Python distribution/native dependencies; this
is not a claim of bit-identical builds across machines. The published executable
has its own BUILD_INFO, file manifest and isolation verification.
