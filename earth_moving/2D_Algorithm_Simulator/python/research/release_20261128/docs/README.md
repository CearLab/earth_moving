# 2D Algorithm Simulator

Updated **28 November 2026**. Explore the 2D planner interactively, compare delivery
and highway/staging sequences, and replay every selected action on the map.

| Edition | Start here |
|---|---|
| [Windows executable](exe/) | Download the **complete** `exe` folder and run `2D Algorithm Simulator.exe`. No Python installation is required. Keep `_internal`, `data` and licenses beside it. |
| [Python source](python/) | Follow [Python setup](python/README.md), then double-click `Start simulator.cmd`. |

Both editions include the latest features and open the prepared 55-pebble scene.
For a browser download, use **Code → Download ZIP** on the `nir_planning` branch,
extract it, then open `earth_moving/2D_Algorithm_Simulator`. Downloading only the
`.exe` file is insufficient.

## What is new

- **Deployment:** clear every pile for manual placement, generate a new deployment
  with a chosen pebble count and seed, and change grid resolution while keeping
  physical map extent and display size fixed. Counts are preserved when remapping.
- **Seven target shapes:** circle, rectangle, ellipse, semicircle, thin L,
  concave L and amorphous. Move and resize them in the editor.
- **Matched wide-method comparison:** Compare Wide independently runs narrow
  target-only, wide target-only, and wide target + highways. Optional hull source
  selection adds matched variants of all three, giving six results and replays.
  The narrow Tom-like baseline always uses target routes without highway staging.
- **Optional spillage in analysis:** predictions, execution and replay share
  integer-conserving deposits; changed material can create sources for later
  actions. Highway-enabled branches rebuild target paths, flow, heat and connectors.
- **Action setup penalties:** charge each complete push, each nonzero empty
  approach, or both. Fees default to zero and can discourage many tiny highway
  moves. Results separate actual travel, setup fees and the optimized score.
- **Selectable pickup:** any segment/cell contact, including corner and edge
  touches, or explicit path waypoints only. The shared setting affects the editor,
  analysis, replay and corresponding bounds.
- **Clearer update highlights:** Reused source paths replaces Unchanged and
  explains why reuse is unavailable after a full refresh or with Updates off.

Existing features remain: manual Analyze with background worker, progress and
cancellation, Hybrid/Annealing/Bound search, seeds, lower/upper bounds and gaps,
shared parameters, target/highway/empty-distance breakdowns, map replay and the
independent highway path-length factor (default **1.25**).

See the [change log](CHANGELOG.md), [analysis guide](docs/ANALYSIS_AND_HIGHWAYS.md),
[controls and parameter guide](docs/PARAMETERS.md), and
[verification notes](docs/VERIFICATION.md). F1/F2 open the offline user and math guides.

## Try a comparison

1. Open **Deployment >** to clear/regenerate piles, change resolution or select a
   target shape. Return to Scene controls for manual Add/Erase/Move operations.
2. Under **Parameters >**, switch to **Pickup / action costs** to choose pickup and
   setup fees. Other groups contain visibility, highway-length, heat and spillage settings.
3. Open **Analyze >**, set the initial rover position, objective, per-method budget,
   search policy and seed. Choose **Compare Wide** for target-only versus highway comparison.
4. Optionally enable **Hull comparison**, then press **Analyze**. Editing never
   starts analysis automatically; changing settings marks previous results outdated.
5. Use the Sources and Wide selectors to see each result, then **Replay** its
   approach/push phases, material changes, fees and state-matched heatmaps.

With fees enabled, Lower/Upper and gaps refer to **score**, not extra physical
distance. Travel is reported separately. With fees zero, scores reduce to the
chosen distance objective. Distances use physical map units; changing cell
resolution preserves map extent but can change discretization and pickup behavior.

## Verification and scope

The release verification records identify checks performed on the staged Python
edition and the relocated Windows bundle, including the real six-method worker,
spillage replay, deployment, all seven shapes, pickup controls and setup fees.
`exe/BUILD_INFO.json`, `exe/FILE_MANIFEST.json` and `python/SOURCE_MANIFEST.json`
identify the bundled sources and files.

Time-limited results are best found, not automatically proven optima. Bounds
certify the selected planner-action model; a large gap is uncertainty, not measured
error. Spillage is an approximate, uncalibrated model without a capacity limit.
Setup penalties approximate decision/turning overhead rather than calculating
turning angles. Neither heat nor these settings establish physical validation or
general algorithm superiority. No separate clean Windows PC/VM was tested.
