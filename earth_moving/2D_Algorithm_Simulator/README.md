# 2D Algorithm Simulator

Updated **25 November 2026**. Interactive 2D material-moving planner with editable
scenes, target/highway path previews, offline sequence analysis and map replay.

| Edition | Start here |
|---|---|
| [Windows executable](exe/) | Download/clone the **complete** `exe` folder and run `2D Algorithm Simulator.exe`. Python is not required. Keep `_internal`, `data` and licenses beside the executable. |
| [Python source](python/) | Follow [Python setup](python/README.md), then run `Start simulator.cmd`. |

Both editions contain the current analysis features and open the prepared
25-by-25, 55-object scene. Downloading the `.exe` file by itself is insufficient.
For a browser download, use the repository's Code → Download ZIP on the
`nir_planning` branch, extract it, and open this folder inside `earth_moving`.

## What changed

- **Analyze** runs only when requested, in a separate process, with progress,
  cancellation, distance bounds, search modes and deterministic seed controls.
- **Wide + Hwy** lets your wide-scope method choose target deliveries or adaptive
  highway transfers. **Target only** disables its highway transfers.
- The **narrow Tom-like comparison always uses target paths only**: default
  half-angle 3 degrees, configurable from 0 to 5; no highway staging.
- Highway transfers move and merge piles. Target paths, heatmaps and connectors
  are refreshed after each push. Hull-only source selection is optional for both
  methods and follows the current piles.
- Results separate target pushing, highway pushing and empty repositioning.
  Replay shows approaches, pushes, changing piles/heatmaps and highway anchors.
- Scene and Analyze parameter panels share their values. The independent
  **Highway path length factor defaults to 1.25**; Unlimited is still available.
- Any push segment touching a source cell, including an edge or corner, collects
  that whole pile under the current cell-contact model.

See the [change log](CHANGELOG.md), [analysis explanation](docs/ANALYSIS_AND_HIGHWAYS.md),
[parameter guide](docs/PARAMETERS.md) and [verification notes](docs/VERIFICATION.md).
F1/F2 in the app open the offline quick and mathematical guides.

## First analysis

1. Edit piles/target and parameters, then wait for the scene rebuild to finish.
2. Open **Analyze**. Set the rover start, objective, budget, search mode and seed.
3. Choose **Wide + Hwy** or **Target only**. Narrow remains target-only in either
   case. Enable **Hull comparison** if desired.
4. Press **Analyze**. Read each method's bounds and complete best-found sequence.
5. Press **Replay** to inspect the sequence. Use the ALL/HULL-ONLY results switch
   to see the matching source restriction when hull comparison is enabled.

Edits never launch analysis automatically. Existing results are labelled outdated
after scene/settings changes. Spillage remains unsupported in sequence analysis;
Analyze asks you to turn it off rather than silently overriding it. Spillage
previews in the editor use an approximate model.

## Reproduction

`exe/BUILD_INFO.json` identifies bundled runtime versions and source hashes.
`exe/FILE_MANIFEST.json` and `python/SOURCE_MANIFEST.json` list release file hashes.
Python analysis reports also record source provenance; for frozen reports use
BUILD_INFO alongside the saved request/results when file-based provenance is null.
The executable passed relocated, development-environment-isolated checks on the
development Windows machine; a separate clean PC/VM was not tested.

Distances are in grid units. Time-limited sequences are not proven optima, and
the optimizer searches planner-selected routes rather than every physically
possible trajectory. Heat is a planning score, not mass, time or a calibrated
physical quantity. No capacity or heading constraint is enforced in this analysis.
The editor's rebuild/verification timing is not a selective-update benchmark.
