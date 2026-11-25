# Simulator changes

## 2026-11-25 — distance analysis and adaptive highways

This release updates both editions from the previously published November 15
executable / November 18 Python snapshot.

### Analysis

- Explicit Analyze action, separate owned worker, atomic progress, cancellation
  and retention of the last safe bounds/complete result.
- Pushing-only or total-travel objective, configurable initial rover position,
  elapsed budget, Hybrid / Annealing / Bound search and random seed.
- Complete-sequence upper bounds, admissible lower bounds and certificate gaps.
  Search limits never imply optimality. Ordinary comparisons do not share solutions.
- Optional convex-hull source restriction for both narrow and wide methods.
- Source and Analyze parameters share one configuration; wide follows scene
  fixed/dynamic visibility. Spillage ON explicitly blocks sequence analysis.

### Highway actions

- Wide can choose direct target delivery or a connector to the planner's selected
  highway anchor. Transfers preserve material and merge endpoint piles.
- Each unseen complete material distribution gets new target routes, flow, heat
  and highway routes. Empty repositioning alone reuses that map.
- Narrow remains a target-only Tom-like baseline, even when Wide + Hwy is selected.
- Separate target-route and highway-route length factors. Highway default is
  **1.25**, with explicit Unlimited and saved custom settings preserved.
- Whole-cell pickup on segment intersection, including edge/corner contact.
  Dead-end highway searches are not accepted as alternate deposit locations.

### Replay and packaging

- Read-only step-by-step approach/push replay, cumulative distance, merged/staged
  piles, hull boundaries and compact state-matched heat snapshots.
- Windows bundle rebuilt with all analysis modules and offline guides.
- Portable Python launchers, pinned runtime requirements and a dated build script.
- Standalone self-test now includes a real owned analysis worker, both routing
  profiles, hull variants, complete delivery, defaults and saved heat replay.

User saves and unrelated research archives are not part of the distribution.
Previously included historical evidence remains dated; it does not validate
new behavior by itself. See the current verification notes for this release.
