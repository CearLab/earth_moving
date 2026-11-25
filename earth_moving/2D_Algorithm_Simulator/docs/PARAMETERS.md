# Parameter guide

Scene → Parameters and Analyze → Parameters (shared) edit the same scene values.
Analyze captures a separate snapshot only when started. Changing settings does
not alter a running replay/result; start a new analysis to evaluate them.

| Control | Meaning in analysis |
|---|---|
| Target angle | Wide's fixed target half-angle. Narrow has its own 0–5 degree comparison angle. |
| Staging/highway angle | Wide's fixed cone toward its selected highway anchor; unused by narrow. |
| Scope: fixed/dynamic | Wide uses fixed angles or distance-dependent angles. Narrow stays fixed and target-only. |
| Dynamic min/max angle | Bounds on Wide's distance-dependent cones. |
| Visibility range factor | Limits target successor visibility relative to distance to the target. |
| Target path length factor | Limits charged target-route length relative to distance to the target boundary. |
| Highway path length factor | Limits full connector length relative to straight source-to-selected-anchor distance. Default **1.25**. |
| Own-path heat weight | Controls how much a source contributes to its own heat. |
| Alignment exponent | Suppresses/spreads contributions that do not align with the flow direction. |
| Heat radial gate | Target-relative angular filter on heat contributions. |
| Anchor min heat ratio | Minimum heat relative to maximum for an anchor candidate. |
| High-heat threshold | Sources already above this heat fraction are skipped for highway transfers. |
| Heat weight | Trades anchor heat against proximity; distance weight is its complement. |
| Spillage coefficient / minimum spill | Editor spill-preview settings; unsupported by sequence analysis. |

Heat/highway settings affect Wide only when **Wide + Hwy** is enabled. Settings
inactive in the selected mode have an asterisk. Spillage ON blocks Analyze
with an explanation instead of silently disabling it.

## Highway limit examples

For a selected anchor 10 grid units straight from the source:

| Factor | Maximum connector length |
|---|---:|
| 1 | 10 |
| **1.25 (default)** | **12.5** |
| 1.5 | 15 |
| Unlimited | No connector-length cap |

This is a detour limit for the complete connector, not a speed multiplier or a
limit on the combined feeder-plus-final-delivery plan. If no connector reaches
the selected anchor within the limit, that action is unavailable. The separate
anchor-selection distance gate still applies.

Minus below factor 1 selects Unlimited; plus from Unlimited selects 1. Existing
explicit saved choices, including Unlimited, are preserved. New scene configs
without a value use 1.25. Old serialized planner states retain their legacy
interpretation so already-cached routes are not relabelled with another cap.

Target search's final edge is charged to the target boundary for its cap, while
the displayed push/replay distance reaches an inside-target cell center. The
highway cap uses the full center-to-center polyline; these two cap conventions
are intentionally distinguished.

## Analysis controls

- **Wide + Hwy / Target only:** chooses Wide's available action types. Narrow is
  always target-only. The choice is saved as `analysis_settings.routes`.
- **Hull comparison:** adds hull-only variants for both methods; use the result
  selector to switch between ALL and HULL-ONLY cards.
- **Initial rover / Set on map:** sets the start for the first empty approach.
- **Objective:** total travel or pushing only. Both components remain reported.
- **Limit:** elapsed-time budget for each variant, not for the entire comparison.
- **Search / Seed:** chooses the search policy and random seed. Search safeguards
  can also stop work and are labelled in the result.
- **Save report:** preserves the request, actual per-method `route_mode`, bounds,
  full best sequence and replay heat data. Narrow's mode is always `target`.
