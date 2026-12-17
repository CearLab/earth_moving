"""
Verify the STRICT cached legal_actions_prune() implementation.

Strict semantics: an action is legal iff its push rectangle contains the
center of at least one occupied cell (same proj/perp test as apply_rect_push),
so legal == "this push would actually move material".

Run from this directory (needs numpy + cv2, same as training):
    python verify_prune_cache.py

Checks, at every visited state:
  1. fast strict result == independent brute-force strict reimplementation
     (recomputes the apply_rect_push particle-selection test from scratch).
  2. strict legal set is a SUBSET of the old bounding-box reference
     (_legal_actions_prune_bbox_reference).
  3. SAFETY: if the grid still has particles and pushes remain, the strict
     legal set must be NON-EMPTY (an empty root would break MCTS).
  4. get_copy() clones share the cache and agree with the parent.
  5. Timing: strict fast path vs the old bbox loop.
"""
import sys
import time
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE))

from push_environment_v1_upd import PushEnvironment  # noqa: E402

GRID_SIZE = 20
PUSH_WIDTH = 0.2
MAX_PUSHES = 3


def build_boundary_points(grid_size):
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
    )


def build_env(grid):
    boundary_points = build_boundary_points(GRID_SIZE)
    n = len(boundary_points)
    return PushEnvironment(
        boundary_points=boundary_points,
        delta_s_options=list(range(-n // 2, n // 2)),
        theta_options=list(np.linspace(0, np.pi, 9)),
        push_width=PUSH_WIDTH,
        initial_pos=0,
        max_pushes=MAX_PUSHES,
        coverage_thresh=0.95,
        occupancy_grid=grid.astype(np.uint8),
        total_occupied=float(max(np.count_nonzero(grid), 1)),
        grid_size=GRID_SIZE,
        action_prune=True,
        k=2.0,
    )


def brute_force_strict(env):
    """Independent reimplementation of the strict rule, straight from
    apply_rect_push's particle-selection block. Deliberately does NOT use
    the cache, so it cross-checks the cached fast path."""
    if env.current_state['num_pushes'] >= env.max_pushes:
        return []
    s_idx = env.current_state['s_idx']
    grid_mask = env.current_state['grid_mask']

    occ_i, occ_j = np.where(grid_mask != 0)
    if len(occ_i) == 0:
        return []
    x, y = env._grid_to_world((occ_i, occ_j))
    centers = np.column_stack([x, y])
    half_w_sq = (env.push_width * 0.5) ** 2

    legal = []
    for idx, (delta_s, theta) in enumerate(env.action_space):
        new_s_idx = env._resolve_push_start_idx(s_idx, delta_s)
        start_point = np.array(env.boundary_points[new_s_idx])
        alpha = env.transform_theta_to_absolute(theta, start_point)
        direction = np.array([np.cos(alpha), np.sin(alpha)])
        t_max = env._compute_ray_box_intersection(start_point, direction)
        if t_max <= 0:
            continue
        rel = centers - start_point
        proj = np.dot(rel, direction)
        perp = rel - proj[:, np.newaxis] * direction
        perp_sq = np.sum(perp * perp, axis=1)
        if np.any((proj >= 0) & (proj <= t_max) & (perp_sq <= half_w_sq)):
            legal.append(idx)
    return legal


def check_state(env, label, failures):
    fast = env.legal_actions_prune()
    brute = brute_force_strict(env)
    bbox = env._legal_actions_prune_bbox_reference()

    if fast != brute:
        failures.append(f"{label}: fast != brute-force strict")
        only_fast = sorted(set(fast) - set(brute))
        only_brute = sorted(set(brute) - set(fast))
        print(f"  MISMATCH [{label}]  fast-only={only_fast[:10]}  brute-only={only_brute[:10]}")
    if not set(fast).issubset(set(bbox)):
        extra = sorted(set(fast) - set(bbox))
        failures.append(f"{label}: strict not subset of bbox")
        print(f"  SUBSET VIOLATION [{label}]  strict-but-not-bbox={extra[:10]}")
    has_particles = np.any(env.current_state['grid_mask'] != 0)
    pushes_left = env.current_state['num_pushes'] < env.max_pushes
    if has_particles and pushes_left and not fast:
        failures.append(f"{label}: EMPTY strict legal set with particles present")
        print(f"  EMPTY LEGAL SET [{label}] — would break MCTS root")
    return fast, bbox


def synth_grid(rng):
    """Random grid with 1-3 rectangles (sometimes empty)."""
    grid = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)
    for _ in range(rng.integers(0, 4)):
        h, w = rng.integers(2, 7), rng.integers(2, 7)
        i0 = rng.integers(0, GRID_SIZE - h)
        j0 = rng.integers(0, GRID_SIZE - w)
        grid[i0:i0 + h, j0:j0 + w] = 1
    return grid


def main():
    rng = np.random.default_rng(0)
    failures = []
    n_checks = 0
    strict_sizes, bbox_sizes = [], []

    # ── 1. Real grids: initial states + random rollouts ──────────────────────
    grids_dir = _HERE.parent / 'alphazero' / 'data' / 'deterministic' / '2_rect_occupancy_grids'
    grid_paths = sorted(grids_dir.glob('*.npy'))[:10] if grids_dir.exists() else []
    print(f"Real grids found: {len(grid_paths)}  ({grids_dir})")

    for gp in grid_paths:
        grid = np.load(gp)
        env = build_env(grid)
        for ep in range(2):
            env.reset()
            done = False
            step = 0
            while not done:
                legal, bbox = check_state(env, f"{gp.stem} ep{ep} step{step}", failures)
                n_checks += 1
                strict_sizes.append(len(legal))
                bbox_sizes.append(len(bbox))
                if not legal:
                    break
                _, _, done, _ = env.step(int(rng.choice(legal)))
                step += 1
            check_state(env, f"{gp.stem} ep{ep} terminal", failures)
            n_checks += 1

    # ── 2. Randomized synthetic states ────────────────────────────────────────
    for trial in range(300):
        env = build_env(synth_grid(rng))
        env.current_state['s_idx'] = int(rng.integers(0, env.boundary_len))
        env.current_state['num_pushes'] = int(rng.integers(0, MAX_PUSHES + 1))
        check_state(env, f"synth{trial}", failures)
        n_checks += 1

    # ── 3. get_copy() clones ──────────────────────────────────────────────────
    env = build_env(synth_grid(rng))
    clone = env.get_copy()
    assert clone._prune_hit_mask is env._prune_hit_mask, "cache not shared by get_copy"
    check_state(clone, "get_copy clone", failures)
    n_checks += 1

    # ── 4. Timing ─────────────────────────────────────────────────────────────
    env = build_env(np.load(grid_paths[0]) if grid_paths else synth_grid(rng))
    n_reps = 200
    t0 = time.perf_counter()
    for _ in range(n_reps):
        env.legal_actions_prune()
    t_fast = (time.perf_counter() - t0) / n_reps
    t0 = time.perf_counter()
    for _ in range(n_reps):
        env._legal_actions_prune_bbox_reference()
    t_bbox = (time.perf_counter() - t0) / n_reps

    print(f"\nChecks run:     {n_checks}")
    print(f"Failures:       {len(failures)}")
    if strict_sizes:
        print(f"Legal set size: strict mean {np.mean(strict_sizes):.0f} "
              f"(min {min(strict_sizes)}, max {max(strict_sizes)})  |  "
              f"bbox mean {np.mean(bbox_sizes):.0f}  |  "
              f"strict/bbox ratio {np.mean(strict_sizes) / max(np.mean(bbox_sizes), 1e-9):.2f}")
    print(f"Timing:         bbox loop {t_bbox * 1e3:.2f} ms/call  |  strict fast "
          f"{t_fast * 1e3:.3f} ms/call  |  speedup x{t_bbox / max(t_fast, 1e-9):.0f}")
    if failures:
        print(f"\nFAIL — {len(failures)} problem(s). Do NOT train with this.")
        sys.exit(1)
    print("\nPASS — strict fast path matches brute force, is a subset of bbox, "
          "and never returns an empty legal set while material remains.")


if __name__ == '__main__':
    main()
