# Analysis, highways and action costs

## Comparison arms

| Selection | Independent arms |
|---|---|
| Target only | Narrow target-only; Wide target-only |
| Wide + Hwy | Narrow target-only; Wide target + highways |
| Compare Wide | Narrow target-only; Wide target-only; Wide target + highways |

Hull comparison adds a matched hull-only variant of every selected arm. Each arm
receives its own time budget; normal comparisons do not share solutions. Narrow
uses a fixed half-angle (default 3°, adjustable 0–5°) and never stages on a highway.
Wide follows the shared scene visibility settings. This is a Tom-like comparison,
not a claim to reproduce every detail of Tom's research implementation.

Hull-only starts must lie on the boundary of the convex hull of current pile
centers and the full target polygon, including collinear edge sources. Interior
piles can still be collected along a permitted route. Eligibility is recomputed
after material moves.

## Actions and changing material

Target actions end at an inside-target cell center. Highway actions end at an
anchor selected by the planner's heat/proximity score, within visibility and
length constraints. A hot cell is a candidate, not an artificial travel discount.
The highway path-length factor defaults to 1.25 and is independent of the target cap.

With spillage off, contacted material moves to the endpoint and merges with any
pile there. Material inside the target is preserved and cannot be picked up again.
With spillage on, the shared predictor supplies per-cell deposits and new delivery
counts. Staged or spilled material remains in the state and may be collected later.
The rover ends at the selected waypoint endpoint in either case. Empty approaches
make no pickups. A complete sequence leaves no pebbles outside the target.

Every unseen distribution gets fresh target routes. Highway-enabled arms also
rebuild flow/velocity, heat and highway connectors; target-only arms skip those.
Identical full distributions reuse their cached maps. Rover position affects
sequence costs, but not material-dependent route construction.

Any-cell-contact mode collects the whole pile when a polyline segment touches its
closed square, even only at a corner/edge. Waypoint-only mode collects only cells
explicitly included in the path. Neither mode adds a shovel-width buffer. Extra
pickups do not themselves increase distance; the selected path length is unchanged.

## Distances, setup fees and scores

Distances are full waypoint polylines between cell centers, scaled by physical
cell edge. Repositioning is straight empty travel from the previous endpoint to
the next source, including the initial approach; there is no final parking trip.

```
Travel        = target pushing + highway pushing + empty repositioning
Total score   = Travel + enabled setup fees
Pushing score = target pushing + highway pushing + enabled setup fees
```

An enabled push fee applies once per complete target/highway action, including
the first action, even if already at its source. It is not charged per waypoint
or bend. An enabled approach fee applies only when empty travel exceeds 1e-9 map
units. Charge can select pushes, approaches or both, with independent amounts.
Both amounts default to zero. Enabled approach fees remain in pushing-only scores
even though empty distance is omitted from that objective.

Fees are equivalent-distance setup overhead, not extra physical travel or measured
turn angles. They can favor fewer actions despite longer actual travel. Cards,
saved steps and replay keep travel and fee components separate. Reports retain
`total`, `pushing`, `repositioning`, `penalties`, `total_score` and `pushing_score`.
With fees active, bounds and gaps are labelled as score bounds/gaps.

## Bounds, budgets and limitations

Upper is the chosen objective score of a complete legal sequence. Lower is an
optimistic certificate for that method's achievable score. The displayed relative
gap is `(Upper - Lower) / Upper`, describing unresolved uncertainty rather than
actual error from the unknown optimum. Interrupted searches retain safe bounds.

Without spillage, total-travel relaxation uses an MST over rover/pile regions and
a virtual target. Target-only pushing uses a farthest-region relaxation. Repeated
whole-cell highway deposits invalidate that latter relaxation, so highway
cell-contact pushing starts from one mandatory physical grid step.

Spillage uses the conservative one-grid-step root floor for either distance
objective. Every non-goal relaxation adds one mandatory enabled push fee; all
other future fees, including approach fees, are optimistically omitted. Exact
frontier expansion can tighten these bounds. Arrival keys preserve rover position
for pushing-only scores too when approach fees are enabled.

Hybrid combines independent randomized legal sequence repair/annealing with bound
search. Annealing may accept worse temporary sequences and restart; Bound focuses
on certified frontier expansion. Exact search can be exponential; more time does
not guarantee a better feasible sequence. Optimal labels require a certificate,
not merely reaching a time limit. Upper bounds require full delivery, not an
unfinished staging plan.

Spillage retains the approximate sampled-curvature estimator. Pickup events on
the selected polyline map to spline sample progress; the spline supplies curvature
and deposits, while charged distance remains the waypoint polyline. Deterministic
integer rounding preserves material, and out-of-arena deposits clamp to edge cells.
There is no capacity enforcement or arc-length normalization; fallback curvature
is artificial. Spillage certificate gaps can be especially weak. See F2 for details.

## Replay and responsiveness

Analyze runs only on request in a separate process. Cancel requests a clean stop;
an unresponsive owned worker can be stopped while retaining its last safe data.
Editing or changing shared parameters marks older snapshots outdated.

Replay is read-only and does not call the planner. Next shows empty approach,
then push. Approach fees accrue in the approach phase; push fees in the push phase.
Purple H marks highway anchors; purple S borders mark non-endpoint spill deposits.
Saved heatmaps correspond to each actual material distribution. Replay stays fixed
while analysis continues; Refresh loads a newer best sequence.
