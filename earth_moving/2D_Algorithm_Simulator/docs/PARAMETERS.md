# Controls and shared parameters

Scene Parameters and Analyze's Parameters (shared) edit the same configuration.
Analyze captures it only when explicitly started. Reports/replays remain tied to
their snapshots; edits mark them outdated rather than changing their meaning.

## Deployment

| Control | Behavior |
|---|---|
| Clear all piles | Removes all material for manual Add pile editing. Undo restores the preceding scene. |
| Pebbles / Seed / Generate | Exact total pebble count; deterministic uniform sampling among non-target cells with replacement. Piles may merge. |
| Cells per side / Apply | 5–100 cells; retains physical map extent and 750-pixel display. Positions snap and merge, preserving total and source/delivered membership. |
| Target | Cycles Circle, Rectangle, Ellipse, Semicircle, Thin L, Concave L and Amorphous at equal area. |
| Smaller/Larger / Move target | Changes target size or position; the target must fit and contain a grid-cell center. |
| Reset original scene | Restores the scene opened at startup. |

Cell edge is map side / cells per side. Distances remain in map units after
resolution changes; snapping can still alter results. The implied shovel width
also changes with cell size under the current cell/shovel relationship.

## Pickup / action costs

Switch to the third parameter group, **Pickup / action costs**.

| Control | Behavior |
|---|---|
| Pickup: any cell contact | Default; whole-pile pickup on fractional, edge or corner intersection of a pushing segment and occupied cell square. |
| Pickup: path waypoints only | Only explicit cells in the selected path are collected. Passing through an unlisted cell does not collect it. |
| Charge | Pushing actions, nonzero approaches, or both. |
| Per pushing action | One fee per complete target or highway push, including the first. Default zero. |
| Per nonzero approach | One fee for empty travel to a source beyond 1e-9 map units. Default zero. |

Fees change in 0.25-map-unit increments; inactive values have an asterisk. Fees
affect sequencing only and do not rebuild the scene. Pickup changes rebuild paths.
Neither starts analysis automatically. Save/load and Undo preserve these settings.

## Visibility, heat and spillage

| Control | Meaning |
|---|---|
| Target angle | Wide fixed target half-angle; Narrow has a separate 0–5° comparison angle, default 3°. |
| Staging/highway angle | Wide's fixed cone toward the chosen anchor. |
| Fixed/dynamic scope; dynamic min/max | Wide uses fixed or distance-dependent angles; Narrow stays fixed and target-only. |
| Visibility range factor | Limits target successors relative to target-boundary distance. |
| Target path length factor | Caps charged target-route length relative to straight distance to the target boundary. |
| Highway path length factor | Caps the full connector relative to straight source-to-anchor distance; default **1.25**, explicit Unlimited available. |
| Own-path heat weight | Own contribution versus heat from other sources. |
| Alignment exponent / heat radial gate | Directional weighting and rejection of heat contributions. |
| Anchor min heat ratio / high-heat threshold | Anchor eligibility and whether a source needs a highway transfer candidate. |
| Heat weight | Anchor heat versus proximity; distance weight is its complement. |
| Spillage ON; coefficient / minimum spill | Enables the approximate loss/deposit model in scene planning and every analysis arm. |

Highway/heat settings apply to the highway-enabled wide arm. Narrow never gains
highway actions. A highway factor of 1.25 allows a 12.5-unit connector to an anchor
10 units away; 1 permits no detour. Minus below 1 selects Unlimited, plus from
Unlimited selects 1. Saved custom values remain intact. The connector must reach
its chosen anchor. Target-cap boundary distance differs from the center-reaching
polyline used for displayed analysis distance.

## Analyze and Display

- **Route mode:** Wide + Hwy, Compare Wide, or Target only; actual modes are saved per arm.
- **Hull comparison:** matched hull-only variants, with Sources and Wide result selectors.
- **Initial rover:** position for the first empty approach.
- **Objective:** total distance/score or pushing distance/score; actual components remain reported.
- **Limit / Search / Seed:** per-method budget, Hybrid/Annealing/Bound and random seed.
- **Save report / Replay:** snapshot, provenance, bounds, sequences, deposits and heat replay data.
- **Updates:** affected-cell highlights; turning it on resets reuse highlighting off.
- **Reused source paths:** green U outlines for skipped source-path calculations. Disabled with a reason after full refresh, before an action, with Updates off or when nothing was reused. It does not mean unchanged counts.
