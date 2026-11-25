# How the analysis works

## The two comparisons

| Selection | Narrow / Tom-like | Wide / proposed method |
|---|---|---|
| Target only | Target routes only | Target routes only |
| Wide + Hwy | Target routes only | Target and highway routes |

Narrow uses its separate fixed half-angle (3 degrees by default). Wide follows
the scene's target and highway visibility settings. Narrow can collect other
piles on a target-delivery path; it never deposits an intermediate staging pile.
It is a Tom-like comparison, not a claim to reproduce every research detail.

Hull comparison adds a variant of each method that can start pushes only from
pile centers on the boundary of the current piles and full target polygon.
Collinear hull-edge sources count. Interior piles can still be picked up along
a permitted route. The hull changes after deliveries and highway transfers.

## Target and highway actions

A target action pushes along the existing planner-selected route to an
inside-target cell center. A highway action pushes to a cell chosen by the
heatmap's heat/proximity anchor score, respecting highway visibility and length
limits. A hot destination is a candidate, not an artificial reduction in distance.

For example, the rover may move A onto H, move B onto H, then push their combined
pile from H to the target. This can avoid repeating a shared delivery leg, but
all feeder pushes and empty approaches must be included before claiming a saving.
The search may also deliver directly whenever that gives a better complete plan.

Under cell-contact pickup, any push segment touching the closed source-cell
square collects the whole pile, even at an edge/corner. The endpoint receives
all collected material, merging with any existing non-target pile there. Material
already in the target is preserved and never collected again. Merely moving a
pile onto a highway is not delivery. A sequence finishes only when nothing
remains outside the target. Repositioning makes no pickups.

## Dynamic updates

After each push:

1. Update material counts and the rover's actual endpoint.
2. Generate target routes for the new material distribution.
3. Recompute flow/velocity and the heatmap.
4. Generate highway connectors from that heatmap.
5. Choose the next action from the resulting routes and source rule.

The hypothetical branches in Analyze follow these same updates. Highway mode
tracks occupied cells and counts, including delivered material; a remaining-pile
bitmask alone cannot represent relocation or merging. An identical material
distribution can reuse its cached routes/heat even at a different rover position.
Rover position still affects total-travel costs. Target-only analysis skips the
global heat/highway calculation.

No arbitrary staging locations are optimized here: highway destinations come
from the existing planner. Spillage is omitted. The material counts and chosen
routes are an abstract 2D model rather than calibrated particle/soil physics.

## Distances and result fields

One grid unit is one cell edge. Pushing uses the full waypoint polyline between
cell centers; empty travel is the straight distance from the previous endpoint
to the next source center. There is no final parking trip.

`Total = target-route pushing + highway-route pushing + empty repositioning`

The pushing objective excludes repositioning from its optimization score but
still reports it. Upper is the objective cost of a complete legal sequence.
Lower is an optimistic bound on that method's achievable objective. The normal
relative certificate gap is `(Upper - Lower) / Upper`; it describes remaining
uncertainty, not measured error from the unknown optimum.

For total travel, the geometric bound uses an MST over the rover, current pile
regions and a relaxed virtual target. With intermediate whole-cell deposits,
the old farthest-pile pushing bound is not assumed valid. Highway-enabled
cell-contact pushing uses a conservative one-grid-step root bound when material
remains; a final nonzero push is necessary. Bound search may tighten it.

Objects collected can include an existing anchor pile. Objects transferred
exclude that already-present merged amount; objects delivered are zero for an
outside endpoint. Reports retain action types, pickup cells and distances.

## Search, budgets and replay

Hybrid spends part of its budget repairing complete sequences with annealing,
then explores a proof frontier. Annealing concentrates on complete-sequence
improvement; Bound explores the proof frontier and completes some prefixes.
These optimize the sequence of planner-generated actions, not arbitrary paths.
Each comparison variant gets its own selected budget. Seeds and all settings
are recorded. Finite-budget results can differ between seeds and repeated runs.

Longer time can find improvements or tighten the lower bound, but can also show
a plateau. A smaller source set can return a shorter best-found route under a
time limit, although restricting an otherwise identical graph cannot improve
its exact optimum. Default comparisons keep searches independent.

Replay is a fixed snapshot. Next advances the empty approach, then the push.
The initial/approach frames use pre-push heat; completed pushes use updated heat.
Heat snapshots are compressed display data tagged to their material states;
playback does not run the planner. Blue dashed lines show empty travel, orange
lines target pushes, and purple/H markers highway connectors/anchors. Pile badges
remain visible under the rover. Refresh loads a newer incumbent if one exists.

Editing or changing route modes marks an old result outdated and does not launch
another analysis. Cancel requests a cooperative stop, then stops only the owned
worker if necessary, preserving safe progress and completed sequences.
