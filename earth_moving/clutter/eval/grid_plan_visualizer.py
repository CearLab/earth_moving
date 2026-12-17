#!/usr/bin/env python3
"""
Occupancy-grid plan visualizer — draw a push plan on ONE grid, no pybullet.

The sibling of ``pybullet_eval_visualizer.py``: instead of executing a push sequence in
the physics simulator and saving a GIF of the pebbles, this applies the pushes to the
grid inside the push ENVIRONMENT itself and draws the result — so you can eyeball any
grid/planner you like without touching pybullet. It runs in two modes:

  REPLAY (--plans): take a plan you ALREADY saved (the ``<save>_plans.json`` written by
    ``eval_az_stoch.py`` / ``compare_az_vs_vanilla_mcts.py``) and re-apply its pushes.
  ONLINE (--occ):  given JUST an occupancy grid ``.npy`` (no saved plan) + a model, PLAN
    the pushes live — AlphaZero / MuZero / Stochastic-MuZero from a ``--ckpt`` and/or a
    torch-free Vanilla MCTS baseline (``--vanilla``) — then draw them with the very same
    grid visuals. The online planners are borrowed from ``pybullet_eval_visualizer`` and
    imported lazily, so the replay / vanilla paths stay torch-free.

Why this works from geometry alone:
    The plans JSON stores each push as (start_point, direction[, shovel]) in the normed
    [0,1] world — exactly the geometry the env's own ``apply_rect_push`` /
    ``apply_stochastic_rect_push`` take (start_point, direction, t_max). So each saved
    push is re-applied to the grid with the SAME material-clearing the env uses at train
    time; no action index / (delta_s, theta) reconstruction is needed, and it stays
    correct whether the plan came from a relative- or absolute-action planner.

    Deterministic replay is EXACT (binary clear). Stochastic replay is ONE realization:
    only the plan geometry was saved, not the realized grids, so re-applying re-samples
    the material redistribution (seeded by --seed for reproducibility).

For each selected planner (AlphaZero / Vanilla MCTS / Optimal, whichever the entry holds)
it writes, into --out_dir (default grouped by plans file + selection, e.g.
grid_plan_output/eval_diverse_stoch_ns400_1/fixed_edge_1_rect_az-mcts/):
    plan_<planner>.png    initial grid + every push, numbered & colored by order
    steps_<planner>.png   a panel strip: initial -> after push 1 -> after push 2 -> …
    replay_<planner>.gif   the grid evolving push-by-push (skip with --no_gif)
plus compare_<grid>.png (side-by-side final plans) when more than one planner is drawn.
All four use the SAME draw_grid_environment style as plan_ (numbered order-colored pushes
+ per-cell occupancy values), so the strip / GIF / comparison read like the plan overlay.

Usage (run from anywhere):
    # List what's in a plans file (keys + which planners each grid has)
    python grid_plan_visualizer.py --plans eval_diverse_stoch_ns400_1_plans.json --list

    # Visualize one grid's AlphaZero plan (grid + geometry auto-loaded from the entry)
    python grid_plan_visualizer.py --plans eval_diverse_stoch_ns400_1_plans.json \
        --grid grid_0007

    # A specific section + planner, matching the plan's env exactly via its ckpt config
    python grid_plan_visualizer.py --plans eval_diverse_stoch_ns400_1_plans.json \
        --key "test_set:diverse_occupancy_grids_gs10_stochastic_test/grid_0007" \
        --planner az,mcts --ckpt data_az/<run>/ckpt/ckpt_best.pth.tar

    # ONLINE: plan live from JUST an occupancy grid + a model (no saved plan). The algo is
    # auto-detected from the ckpt's config; env geometry (incl. enable_angled_shovel) too.
    python grid_plan_visualizer.py --occ .../diverse_..._test/occ_0025.npy \
        --ckpt data_az/<run>/ckpt/ckpt_best.pth.tar --num_simulations 400

    # ONLINE with the Vanilla-MCTS baseline drawn alongside the model, for comparison
    python grid_plan_visualizer.py --occ .../occ_0025.npy \
        --ckpt data_az/<run>/ckpt/ckpt_best.pth.tar --vanilla --num_simulations 400

Env geometry:
    push_width / grid_size / stochasticity / coverage_thresh drive the swath + clearing.
    Pass --ckpt or --config to read them from the run's saved total_config.py (guarantees
    they match the plan). Otherwise grid_size and stochasticity are auto-detected from the
    grid itself (a fractional grid ⇒ stochastic), and the rest fall back to the gs10
    defaults; override any of them with the explicit flags.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import warnings
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use('Agg')            # headless: never open a window
from matplotlib import pyplot as plt   # same pyplot singleton draw_grid_environment draws on

# ── path setup ────────────────────────────────────────────────────────────────
_HERE     = Path(__file__).resolve().parent             # clutter/eval/
_PKG_ROOT = _HERE.parents[1]                            # earth_moving/ (package root)
_VANILLA  = _PKG_ROOT / 'clutter' / 'mcts_vanilla_v1'
_LZ_ROOT  = _PKG_ROOT / 'algorithms' / 'LightZero'     # a 'data_az/<run>/…' --ckpt lives HERE
# _HERE so the online mode can `import pybullet_eval_visualizer` (sibling) from any cwd —
# that lazy import also runs its path setup, adding the LightZero zoo.* paths the neural
# planners need. It stays out of the replay/vanilla paths, which remain torch-free.
for _p in [str(_VANILLA), str(_HERE)]:
    if _p not in sys.path:
        sys.path.insert(0, _p)

from push_environment_gym_wrapper import PushEnvironmentGym          # noqa: E402
from push_environment_v1_upd import SHOVEL_PUSH_PROBS                # noqa: E402  (valid shovel keys)


# ── gs10 defaults (mirror pybullet_eval_visualizer.build_spec) ────────────────
_DEFAULTS = dict(push_width=0.2, coverage_thresh=0.95, reward_k=4.0, square_size=500)


# ─────────────────────────────────────────────────────────────────────────────
# Optional: pull env geometry from the run's saved config (torch-free)
# ─────────────────────────────────────────────────────────────────────────────

def resolve_ckpt_path(val):
    """Resolve a --ckpt the way compare_all_algorithms.resolve_ckpt does: an exact path OR a
    glob, tried against BOTH the cwd and the LightZero root. A 'data_az/<run>/ckpt/…' path lives
    under the LightZero root (NOT clutter/eval), so without this a bare relative ckpt only resolves
    when you launch from the LightZero dir — and both torch.load AND find_saved_config (which reads
    the run's total_config.py) miss it. Resolving early fixes the FileNotFoundError and lets the
    ckpt's own saved config drive enable_angled_shovel. Returns the resolved absolute path (str), or
    the value unchanged if nothing matched (so the downstream loader still raises a clear error).
    Torch-free: pure Path/glob — does NOT import compare_all_algorithms (keeps replay/vanilla clean)."""
    if not val:
        return val
    if any(ch in val for ch in '*?['):                       # glob → newest match
        for root in (Path.cwd(), _LZ_ROOT):
            matches = sorted(root.glob(val), key=lambda q: q.stat().st_mtime)
            if matches:
                chosen = matches[-1]
                if len(matches) > 1:
                    print(f"  [online] ckpt glob {val!r} -> {len(matches)} matches, newest: {chosen}")
                return str(chosen)
        return val
    for cand in (Path(val), _LZ_ROOT / val):                 # exact path (cwd, then LightZero root)
        if cand.exists():
            return str(cand)
    return val


def find_saved_config(ckpt_path):
    """total_config.py saved next to a checkpoint (mirrors the eval loaders), or None."""
    ckpt_path = Path(ckpt_path)
    run_dir = ckpt_path.parent.parent if ckpt_path.parent.name == 'ckpt' else ckpt_path.parent
    for fn in ('total_config.py', 'formatted_total_config.py'):
        cand = run_dir / fn
        if cand.is_file():
            return cand
    return None


def load_saved_config(path) -> dict:
    """Exec a compile_config(save_cfg=True) dump and return its env dict. Plain exec (no
    ding / torch), so this stays importable on the Windows / vanilla-only box."""
    path = Path(path)
    ns = {'inf': float('inf'), 'nan': float('nan'),
          'Infinity': float('inf'), 'NaN': float('nan'), 'np': np, 'array': np.array}
    exec(compile(path.read_text(encoding='utf-8'), str(path), 'exec'), ns)
    for name in ('exp_config', 'main_config', 'cfg', 'config'):
        if isinstance(ns.get(name), dict):
            return dict(ns[name].get('env', {}))
    raise ValueError(f"no exp_config/main_config dict found in {path}")


def load_saved_policy_type(path) -> str:
    """The ``policy.type`` string from a saved total_config.py (e.g. 'alphazero',
    'muzero', 'stochastic_muzero'), lowercased, or '' if none — used by online mode to
    route a ckpt to the right planner without asking. Same plain exec as
    ``load_saved_config`` (no ding / torch)."""
    path = Path(path)
    ns = {'inf': float('inf'), 'nan': float('nan'),
          'Infinity': float('inf'), 'NaN': float('nan'), 'np': np, 'array': np.array}
    exec(compile(path.read_text(encoding='utf-8'), str(path), 'exec'), ns)
    for name in ('exp_config', 'main_config', 'cfg', 'config'):
        d = ns.get(name)
        if isinstance(d, dict):
            return str(d.get('policy', {}).get('type', '')).lower()
    return ''


# ─────────────────────────────────────────────────────────────────────────────
# Env build + geometry
# ─────────────────────────────────────────────────────────────────────────────

def _build_boundary_points(grid_size: int):
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
    )


def load_grid(grid_path: str, stochastic: bool):
    """Load an occupancy .npy exactly like the neural env / build_gym_env: stochastic
    grids keep FRACTIONAL occupancy (float, summed); deterministic grids are binarized
    (uint8, counted). Returns (grid, total_occupied)."""
    grid = np.load(grid_path)
    if stochastic:
        grid = grid.astype(np.float32)
        total_occupied = float(np.sum(grid))
    else:
        grid = grid.astype(np.uint8)
        total_occupied = float(np.count_nonzero(grid))
    return grid, total_occupied


def detect_stochastic(grid_path: str) -> bool:
    """A grid with any fractional cell in (0,1) is a stochastic occupancy grid; a purely
    binary grid is deterministic. Used as the default when no config says otherwise."""
    g = np.load(grid_path).astype(np.float32)
    return bool(np.any((g > 1e-6) & (g < 1.0 - 1e-6)))


def build_push_env(grid, total_occupied, params) -> PushEnvironmentGym:
    """Build the push env for replay/rendering with the plan's geometry. delta_s /
    theta options match the training env; only start_point + direction + push_width are
    actually used by the direct apply, so the action space is irrelevant here."""
    gs = int(params['grid_size'])
    bp = _build_boundary_points(gs)
    n = len(bp)
    ratio = max(int(params['square_size']) // gs, 1)
    env = PushEnvironmentGym(
        boundary_points=bp,
        delta_s_options=list(range(-n // 2, n // 2)),
        theta_options=list(np.linspace(0, np.pi, 9)),
        push_width=float(params['push_width']),
        initial_pos=0,
        max_pushes=int(params.get('max_pushes', 5)),
        coverage_thresh=float(params['coverage_thresh']),
        occupancy_grid=grid,
        total_occupied=total_occupied,
        total_pixels_in_cell=float(ratio * ratio),
        grid_size=gs,
        stochasticity=bool(params['stochastic']),
    )
    env.push_env.k = float(params['reward_k'])
    return env


# ─────────────────────────────────────────────────────────────────────────────
# Plan loading (from <save>_plans.json)
# ─────────────────────────────────────────────────────────────────────────────

_PLANNER_KEYS = {'az': 'az_pushes', 'mcts': 'mcts_pushes', 'optimal': 'optimal_pushes'}


def push_tuple(push: dict):
    """One saved push dict -> (start_point, direction, shovel) for apply/draw. A null /
    missing shovel means the flat blade; an unknown blade also falls back to flat."""
    sp = np.asarray(push['start_point'], dtype=float)
    d  = np.asarray(push['direction'], dtype=float)
    sv = push.get('shovel') or 'flat'
    if sv not in SHOVEL_PUSH_PROBS:
        sv = 'flat'
    return sp, d, sv


def planners_in_entry(entry: dict) -> list:
    """Which planners this grid's entry actually holds, in a stable order."""
    return [name for name in ('az', 'mcts', 'optimal')
            if entry.get(_PLANNER_KEYS[name])]


def get_plan_pushes(entry: dict, planner: str, run: int):
    """Return the list of push dicts for a planner. az/mcts store one plan PER RUN
    (list of runs); optimal stores a single plan. Returns (pushes, run_used)."""
    raw = entry.get(_PLANNER_KEYS[planner])
    if not raw:
        return None, None
    if planner == 'optimal':
        return raw, None                          # single plan, not per-run
    run = max(0, min(int(run), len(raw) - 1))     # clamp into the saved runs
    return raw[run], run


def resolve_entry(plans: dict, key: str, grid: str, section: str):
    """Pick one grid entry. --key selects exactly; otherwise --grid (stem) is matched,
    disambiguated by --section if several sections reused the same filename. Returns
    (chosen_key, entry) or raises SystemExit with a helpful listing."""
    if key:
        if key not in plans:
            sys.exit(f"--key {key!r} not in plans file. Use --list to see the {len(plans)} keys.")
        return key, plans[key]
    if not grid:
        sys.exit("Pass --grid <stem> (or --key <section/stem>). Use --list to see options.")
    # Be forgiving: a full "<section>/<stem>" key copied straight from --list is accepted here too.
    if grid in plans:
        return grid, plans[grid]
    # keys are "<section>/<stem>"; match on the stem after the LAST '/'
    matches = [k for k in plans if k.rsplit('/', 1)[-1] == grid]
    if section:
        matches = [k for k in matches if k.rsplit('/', 1)[0] == section]
    if not matches:
        sys.exit(f"No entry for grid {grid!r}"
                 f"{f' in section {section!r}' if section else ''}. Use --list.")
    if len(matches) > 1:
        opts = '\n  '.join(matches)
        sys.exit(f"grid {grid!r} is ambiguous across sections; pass --section or --key:\n  {opts}")
    return matches[0], plans[matches[0]]


# ─────────────────────────────────────────────────────────────────────────────
# Replay + render
# ─────────────────────────────────────────────────────────────────────────────

def _apply_one(pe, grid, sp, d, sv, stochastic):
    """Apply a single saved push to the grid via the env's own geometry-based clear
    (same call apply_push makes internally). Returns a NEW grid (inputs untouched)."""
    t_max = pe._compute_ray_box_intersection(sp, d)
    if t_max <= 0:
        return grid.copy()                        # push sweeps outside the domain -> no-op
    if stochastic:
        return pe.apply_stochastic_rect_push(grid, sv, sp, d, t_max)
    return pe.apply_rect_push(grid, sp, d, t_max)


def replay_plan(pe, initial_grid, tuples, stochastic):
    """Apply the plan push-by-push. Returns (grids, coverages) where grids[k] is the
    grid state after k pushes (grids[0] = initial) and coverages[k] its coverage."""
    grids = [initial_grid.copy()]
    covs  = [float(pe.compute_coverage(grids[0]))]
    g = initial_grid
    for (sp, d, sv) in tuples:
        g = _apply_one(pe, g, sp, d, sv, stochastic)
        grids.append(g.copy())
        covs.append(float(pe.compute_coverage(g)))
    return grids, covs


def _plan_style_array(pe, grid, pushes, current_push=None, title=None):
    """Render ONE frame in the SAME style as plan_<planner>.png — i.e. through
    draw_grid_environment (numbered, order-colored push rectangles + per-cell occupancy
    values + grid lines) — and capture it to a uint8 RGB array so the steps panel and the
    GIF share that look instead of the plainer render_frame_to_array style.

    draw_grid_environment only saves-to-file or shows, so we let it build its figure
    (save_path=None), then grab that figure off the Agg canvas. Its 8x8 canvas is fixed,
    so every frame comes out the same size (a clean GIF needs uniform frames). An optional
    title overrides the hardcoded "Occupancy Grid" so each frame still shows its step /
    coverage without touching the shared env method."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')          # silence the Agg "cannot show" note on plt.show()
        pe.draw_grid_environment(grid, pushes=list(pushes), current_push=current_push,
                                 annotate_order=True, save_path=None)
    fig = plt.gcf()
    if title is not None and fig.axes:
        fig.axes[0].set_title(title)
    buf, (w, h) = fig.canvas.print_to_buffer()   # renders + returns RGBA bytes
    plt.close(fig)
    return np.frombuffer(buf, np.uint8).reshape(h, w, 4)[..., :3].copy()


def build_step_frames(pe, grids, covs, tuples):
    """Panel frames in plan style: initial (previewing push 1) then one per completed push."""
    frames = [_plan_style_array(
        pe, grids[0], [], current_push=(tuples[0] if tuples else None),
        title=f'initial  (cov {covs[0]:.2f})')]
    for i in range(len(tuples)):
        frames.append(_plan_style_array(
            pe, grids[i + 1], tuples[:i + 1],
            title=f'after push {i + 1}  (cov {covs[i + 1]:.2f})'))
    return frames


def build_gif_frames(pe, grids, covs, tuples):
    """Evolution frames in plan style: for each push a PRE frame (grid before, the upcoming
    push highlighted in orange over the numbered past pushes) then a POST frame (grid
    after). Reads as 'about to push -> result'."""
    frames = []
    for i, (sp, d, sv) in enumerate(tuples):
        frames.append(_plan_style_array(
            pe, grids[i], tuples[:i], current_push=(sp, d, sv),
            title=f'push {i + 1}  (cov {covs[i]:.2f})'))
        frames.append(_plan_style_array(
            pe, grids[i + 1], tuples[:i + 1],
            title=f'after push {i + 1}  (cov {covs[i + 1]:.2f})'))
    return frames


def save_panels(frames, out_path, cols=None):
    """Arrange rendered RGB frames into one PNG (Agg, headless-safe)."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    n = len(frames)
    cols = cols or min(n, 4)
    rows = int(np.ceil(n / cols))
    fig = Figure(figsize=(cols * 3.2, rows * 3.2), dpi=120)
    FigureCanvasAgg(fig)
    for idx, fr in enumerate(frames):
        ax = fig.add_subplot(rows, cols, idx + 1)
        ax.imshow(fr)
        ax.axis('off')
    fig.tight_layout(pad=0.3)
    fig.savefig(str(out_path))


def save_gif(frames, path, fps):
    try:
        import imageio.v2 as imageio
        imageio.mimsave(str(path), frames, fps=fps)
    except Exception:
        from PIL import Image
        imgs = [Image.fromarray(f) for f in frames]
        imgs[0].save(str(path), save_all=True, append_images=imgs[1:],
                     duration=int(1000 / max(fps, 1)), loop=0)


def _render_one(pe, grid, label, tuples, params, out_dir, args):
    """Replay `tuples` on `grid` and write plan_/steps_/replay_ for ONE planner; return
    (label, final_frame) for the side-by-side compare. Shared by both modes — the saved-plan
    replay and the online plan feed IDENTICAL (start_point, direction, shovel) tuples here, so
    the outputs read the same. Stochastic replay is seeded for reproducibility (only geometry
    drives it; the material redistribution is re-sampled — one realization)."""
    np.random.seed(args.seed)
    grids, covs = replay_plan(pe, grid, tuples, params['stochastic'])
    success = covs[-1] >= params['coverage_thresh']
    print(f"    coverage: {covs[0]:.3f} -> {covs[-1]:.3f}   "
          f"success={'yes' if success else 'no'} (thresh {params['coverage_thresh']})")

    # 1. numbered plan overlay on the initial grid (draw_grid_environment does its own fig)
    pe.draw_grid_environment(grid, pushes=tuples, annotate_order=True,
                             save_path=str(out_dir / f'plan_{label}.png'))
    # 2. panel strip of the state after each push
    save_panels(build_step_frames(pe, grids, covs, tuples),
                out_dir / f'steps_{label}.png')
    # 3. evolution GIF
    if not args.no_gif and tuples:
        frames = build_gif_frames(pe, grids, covs, tuples)
        frames += [frames[-1]] * 3          # hold on the final cleared grid
        save_gif(frames, out_dir / f'replay_{label}.gif', args.gif_fps)
        print(f"    wrote plan_{label}.png, steps_{label}.png, replay_{label}.gif")
    else:
        print(f"    wrote plan_{label}.png, steps_{label}.png")

    return (label, _plan_style_array(
        pe, grids[-1], tuples,
        title=f'{label}: {len(tuples)} pushes  (cov {covs[-1]:.2f})'))


def _write_compare(final_frames, out_dir, compare_name):
    """Side-by-side final-plan panel when more than one planner was drawn."""
    if len(final_frames) <= 1:
        return
    cname = compare_name.rsplit('/', 1)[-1]
    save_panels([fr for _, fr in final_frames],
                out_dir / f'compare_{cname}.png', cols=len(final_frames))
    print(f"\n  compare_{cname}.png  ({', '.join(pl for pl, _ in final_frames)})")


# ─────────────────────────────────────────────────────────────────────────────
# Online planning (--occ): plan live from just the grid, no saved plan. The planners
# are borrowed from pybullet_eval_visualizer and imported lazily, so the replay and the
# torch-free Vanilla paths never pull torch.
# ─────────────────────────────────────────────────────────────────────────────

_ALGO_LABEL = {'alphazero': 'az', 'muzero': 'mz', 'stochastic_muzero': 'smz'}


def _params_to_spec(params):
    """The env `spec` dict pybullet_eval_visualizer's planners expect (build_spec shape).
    compare_all_algorithms._apply_env_spec (called by plan_alphazero/plan_muzero) reads
    every one of these keys by subscript, so all must be present."""
    return dict(
        grid_size=int(params['grid_size']),
        push_width=float(params['push_width']),
        max_pushes=int(params.get('max_pushes', 5)),
        coverage_thresh=float(params['coverage_thresh']),
        reward_k=float(params['reward_k']),
        stochasticity=bool(params['stochastic']),
        regime='stochastic' if params['stochastic'] else 'deterministic',
        enable_angled_shovel=bool(params.get('enable_angled_shovel', False)),
    )


def _detect_algo(ckpt, cfg_path):
    """Route a ckpt to a planner: prefer the saved config's policy.type, fall back to a
    hint in the ckpt path. Returns 'alphazero' / 'muzero' / 'stochastic_muzero' or None."""
    if cfg_path is not None:
        try:
            t = load_saved_policy_type(cfg_path)
            if 'alphazero' in t:          return 'alphazero'
            if 'stochastic_muzero' in t:  return 'stochastic_muzero'
            if 'muzero' in t:             return 'muzero'
        except Exception:
            pass
    low = str(ckpt).lower()
    if 'alphazero' in low:                                           return 'alphazero'
    if 'stochastic_muzero' in low or 'stmz' in low or 'smz' in low:  return 'stochastic_muzero'
    if 'muzero' in low or 'mz' in low:                               return 'muzero'
    return None


def _online_tuple(sp, d, sv):
    """A build_paths_from_steps push (start_n, direction, shovel) -> the (sp, d, sv) tuple
    the replay/render pipeline consumes, with the SAME flat-blade fallback as push_tuple
    (a None / unknown blade renders + clears as flat, never KeyErrors SHOVEL_PUSH_PROBS)."""
    sv = sv or 'flat'
    if sv not in SHOVEL_PUSH_PROBS:
        sv = 'flat'
    return np.asarray(sp, dtype=float), np.asarray(d, dtype=float), sv


def plan_online(algo, ckpt, occ_path, spec, num_simulations):
    """Plan a push sequence LIVE with the chosen planner. Returns (tuples, summary) where
    tuples = [(start_point, direction, shovel), …] in normed [0,1] world — exactly the shape
    replay_plan / draw_grid_environment take. The planners live in pybullet_eval_visualizer;
    importing it lazily also runs its path setup (adding the LightZero zoo.* paths the neural
    planners need) and keeps this module torch-free until an online neural plan is requested.
    (Vanilla stays torch-free; AlphaZero / MuZero pull torch on call — run those on the
    GPU/Linux box.)"""
    import pybullet_eval_visualizer as pev   # lazy: torch only pulled when a neural planner runs

    if algo == 'vanilla':
        grid, _ = load_grid(occ_path, spec['stochasticity'])
        steps, push_env, summary = pev.plan_vanilla(grid, spec, num_simulations)
    elif algo == 'alphazero':
        steps, push_env, summary = pev.plan_alphazero(ckpt, occ_path, spec, num_simulations)
    else:  # 'muzero' / 'stochastic_muzero' — plan_muzero auto-detects via load_mz_policy
        steps, push_env, summary = pev.plan_muzero(ckpt, occ_path, spec, num_simulations)

    _, pushes, _ = pev.build_paths_from_steps(push_env, steps)
    tuples = [_online_tuple(sp, d, sv) for (sp, d, sv) in pushes]
    return tuples, summary


def run_online(args):
    """--occ mode: plan live from just an occupancy grid + a model, then draw with the same
    grid visuals as the saved-plan replay. Keeps the existing --plans path fully intact."""
    occ_path = args.occ
    if not Path(occ_path).is_file():
        sys.exit(f"--occ grid not found: {occ_path!r}")

    # Resolve --ckpt against the cwd AND the LightZero root up front (a 'data_az/…' ckpt lives
    # under the latter). Do it BEFORE config discovery / algo detection so find_saved_config reads
    # the run's OWN total_config.py — that's the authoritative enable_angled_shovel — and torch.load
    # later gets a real path instead of a cwd-relative miss.
    if args.ckpt:
        resolved = resolve_ckpt_path(args.ckpt)
        if resolved != args.ckpt:
            print(f"  [online] resolved ckpt -> {resolved}")
        args.ckpt = resolved

    # Which planners to run: the --ckpt model (algo auto-detected) and/or the Vanilla baseline.
    plan_jobs = []                                        # list of (label, algo)
    if args.ckpt:
        cfg_path = args.config or find_saved_config(args.ckpt)
        algo = args.algo if args.algo != 'auto' else _detect_algo(args.ckpt, cfg_path)
        if algo is None:
            sys.exit("could not tell which planner this --ckpt is (no policy.type in its config, "
                     "no hint in its path). Pass --algo {alphazero,muzero,stochastic_muzero}.")
        plan_jobs.append((_ALGO_LABEL.get(algo, algo), algo))
    if args.vanilla:
        plan_jobs.append(('vanilla', 'vanilla'))
    if not plan_jobs:
        sys.exit("online mode (--occ) needs a model to plan with: pass --ckpt <model> and/or --vanilla.")

    params = _resolve_params(args, occ_path)
    spec = _params_to_spec(params)

    # Output dir: grid_plan_output/online/<occ_stem>_<labels>[_ns<N>].
    if args.out_dir:
        out_dir = Path(args.out_dir)
    else:
        stem = re.sub(r'[^A-Za-z0-9._-]+', '_', Path(occ_path).stem).strip('_') or 'grid'
        name = f"{stem}_{'-'.join(lbl for lbl, _ in plan_jobs)}"
        if args.num_simulations:
            name += f"_ns{args.num_simulations}"
        out_dir = _HERE / 'grid_plan_output' / 'online' / name
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n{'=' * 70}")
    print("  GRID PLAN VISUALIZER — ONLINE (plan live from the occ grid, no pybullet)")
    print(f"{'=' * 70}")
    print(f"  occ:      {occ_path}")
    print(f"  ckpt:     {args.ckpt or '(none)'}")
    print(f"  env:      grid_size={params['grid_size']}  push_width={params['push_width']}  "
          f"stochastic={params['stochastic']}  cov_thresh={params['coverage_thresh']}  "
          f"reward_k={params['reward_k']}  angled={params['enable_angled_shovel']}")
    print(f"  planners: {', '.join(f'{lbl}({algo})' for lbl, algo in plan_jobs)}   "
          f"num_simulations={args.num_simulations}")
    print(f"  out_dir:  {out_dir}")
    if params['stochastic']:
        print("  NOTE: stochastic — each planner picks its pushes under its OWN realization; "
              f"the drawn grids re-apply them under one --seed {args.seed} realization.")

    # A fresh render env (plan geometry) — the planned pushes are re-applied on it exactly as
    # the saved-plan replay does, so both modes share the whole render pipeline.
    grid, total_occupied = load_grid(occ_path, params['stochastic'])
    env = build_push_env(grid, total_occupied, params)
    pe = env.get_push_env()

    final_frames = []
    for label, algo in plan_jobs:
        print(f"\n  ── {label} ({algo}) — planning (ns={args.num_simulations}) ──")
        tuples, summary = plan_online(algo, args.ckpt, occ_path, spec, args.num_simulations)
        if summary:
            print(f"    planner: {len(tuples)} pushes, cov {summary.get('coverage', float('nan')):.3f}, "
                  f"success={'yes' if summary.get('success') else 'no'} (its own realization)")
        final_frames.append(_render_one(pe, grid, label, tuples, params, out_dir, args))

    _write_compare(final_frames, out_dir, Path(occ_path).stem)
    print(f"\n  Done. Outputs in {out_dir}\n")


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def _resolve_params(args, sample_grid_path):
    """Assemble the env geometry: config (if --ckpt/--config) < auto-detect < explicit
    flags. grid_size/stochasticity auto-detect from the grid when nothing overrides."""
    params = dict(_DEFAULTS)
    params['max_pushes'] = 5
    params['grid_size'] = None
    params['stochastic'] = None
    params['enable_angled_shovel'] = False   # blade DoF; on only for _angled7 ckpts

    cfg_path = args.config or (find_saved_config(args.ckpt) if args.ckpt else None)
    config_loaded = cfg_path is not None
    if config_loaded:
        env = load_saved_config(cfg_path)
        params.update(
            grid_size=int(env.get('grid_size', 10)),
            push_width=float(env.get('push_width', _DEFAULTS['push_width'])),
            coverage_thresh=float(env.get('coverage_thresh', _DEFAULTS['coverage_thresh'])),
            reward_k=float(env.get('reward_k', _DEFAULTS['reward_k'])),
            square_size=int(env.get('square_size', _DEFAULTS['square_size'])),
            max_pushes=int(env.get('max_pushes', 5)),
            stochastic=bool(env.get('stochasticity', False)),
            # For an online ckpt this config is the ckpt's OWN total_config.py (authoritative),
            # so an _angled7 run reports True here and the model head / env action space agree.
            enable_angled_shovel=bool(env.get('enable_angled_shovel', False)),
        )
        print(f"  env params from config: {cfg_path}")

    # Auto-detect the two grid-derivable params when config didn't set them.
    if params['grid_size'] is None:
        params['grid_size'] = int(np.load(sample_grid_path).shape[0])
    if params['stochastic'] is None:
        params['stochastic'] = detect_stochastic(sample_grid_path)

    # No saved total_config.py next to the ckpt (this happens — LightZero AZ doesn't always
    # drop one in the run dir; load_az_policy then falls back to the REPO alphazero_s_config,
    # whose enable_angled_shovel toggle is True once angled ckpts have been trained). Match
    # that: the exp-name '_angled' tag is the reliable signal a ckpt is angled, so infer it
    # here — otherwise the spec says flat (360) while the model head is angled (2520) and
    # load_az_policy raises the mismatch. Overridable with --flat / --angled.
    if not config_loaded and args.ckpt and 'angled' in str(args.ckpt).lower():
        params['enable_angled_shovel'] = True
        print("  [online] no saved config; ckpt name carries '_angled' -> "
              "enable_angled_shovel=True (override with --flat if this is a flat ckpt)")

    # Explicit flags always win.
    if args.grid_size is not None:      params['grid_size'] = args.grid_size
    if args.push_width is not None:     params['push_width'] = args.push_width
    if args.coverage_thresh is not None: params['coverage_thresh'] = args.coverage_thresh
    if args.reward_k is not None:       params['reward_k'] = args.reward_k
    if args.square_size is not None:    params['square_size'] = args.square_size
    if args.stochastic:                 params['stochastic'] = True
    if args.deterministic:              params['stochastic'] = False
    if getattr(args, 'angled', False):  params['enable_angled_shovel'] = True
    if getattr(args, 'flat', False):    params['enable_angled_shovel'] = False
    return params


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    # REPLAY mode (--plans): re-apply a plan saved by the eval tools.
    ap.add_argument('--plans', default=None, help='REPLAY: <save>_plans.json from the eval tools')
    ap.add_argument('--list', action='store_true',
                    help='List every key (section/grid) + its planners and push counts, then exit')
    ap.add_argument('--key', default=None, help='Exact entry key "<section>/<grid_stem>"')
    ap.add_argument('--grid', default=None, help='Grid stem (e.g. grid_0007); disambiguate with --section')
    ap.add_argument('--section', default=None, help='Section label to disambiguate --grid (e.g. "fixed")')
    ap.add_argument('--planner', default='all',
                    help="Which plan(s): comma list of az,mcts,optimal or 'all' (default: all present)")
    ap.add_argument('--run', type=int, default=0, help='Which saved run to use for az/mcts (default 0)')
    ap.add_argument('--grid_file', default=None,
                    help="Override the entry's grid_path (if the saved absolute path is not on this box)")

    # ONLINE mode (--occ): plan live from just the occ grid + a model (no saved plan).
    ap.add_argument('--occ', default=None,
                    help='ONLINE: occupancy grid .npy to plan on live (no --plans). Needs --ckpt and/or --vanilla')
    ap.add_argument('--algo', default='auto',
                    choices=['auto', 'alphazero', 'muzero', 'stochastic_muzero'],
                    help="Online: planner for --ckpt (default auto-detect from its config / path)")
    ap.add_argument('--vanilla', action='store_true',
                    help='Online: also plan with the torch-free Vanilla MCTS baseline (drawn alongside)')
    ap.add_argument('--num_simulations', type=int, default=400,
                    help='Online: search budget per planner (default 400)')

    # env geometry (optional; --ckpt/--config match the plan exactly)
    ap.add_argument('--ckpt', default=None, help='Read env params from the total_config.py beside this ckpt')
    ap.add_argument('--config', default=None, help='Read env params from this total_config.py directly')
    ap.add_argument('--grid_size', type=int, default=None)
    ap.add_argument('--push_width', type=float, default=None)
    ap.add_argument('--coverage_thresh', type=float, default=None)
    ap.add_argument('--reward_k', type=float, default=None)
    ap.add_argument('--square_size', type=int, default=None)
    ap.add_argument('--stochastic', action='store_true', help='Force stochastic replay/clearing')
    ap.add_argument('--deterministic', action='store_true', help='Force deterministic replay/clearing')
    ap.add_argument('--angled', action='store_true',
                    help='Force enable_angled_shovel on (online usually auto-reads it from the ckpt config)')
    ap.add_argument('--flat', action='store_true', help='Force enable_angled_shovel off')

    # outputs
    ap.add_argument('--out_dir', default=None,
                    help='Output dir (default grid_plan_output/<plans_name>/<section>_<grid>_<planners>)')
    ap.add_argument('--no_gif', action='store_true', help='Skip the evolution GIF')
    ap.add_argument('--gif_fps', type=int, default=2, help='GIF frames/sec (default 2 — pre/post per push)')
    ap.add_argument('--seed', type=int, default=42, help='RNG seed for stochastic replay reproducibility')
    args = ap.parse_args()

    # ── mode dispatch ─────────────────────────────────────────────────────────
    if args.occ:
        if args.plans:
            sys.exit("pass EITHER --plans (replay a saved plan) OR --occ (plan online), not both.")
        run_online(args)
        return
    if not args.plans:
        sys.exit("nothing to do: pass --plans <file> to replay a saved plan, or "
                 "--occ <grid.npy> to plan online from just the occupancy grid. See --help.")

    plans = json.loads(Path(args.plans).read_text(encoding='utf-8'))
    if not plans:
        sys.exit(f"{args.plans} holds no plans.")

    # ── --list: show what's available and stop ────────────────────────────────
    if args.list:
        print(f"\n{len(plans)} grid(s) in {args.plans}:\n")
        for k in sorted(plans):
            e = plans[k]
            bits = []
            for name in ('az', 'mcts', 'optimal'):
                p = e.get(_PLANNER_KEYS[name])
                if p:
                    bits.append(f"{name}({len(p)} run{'s' if name != 'optimal' and len(p) != 1 else ''})"
                                if name != 'optimal' else f"{name}({len(p)} pushes)")
            print(f"  {k:<60}  {', '.join(bits)}")
        print()
        return

    chosen_key, entry = resolve_entry(plans, args.key, args.grid, args.section)
    grid_path = args.grid_file or entry.get('grid_path')
    if not grid_path or not Path(grid_path).is_file():
        sys.exit(f"grid file not found: {grid_path!r}. Pass --grid_file <path> to override "
                 f"(the entry recorded {entry.get('grid_path')!r}).")

    # which planners to draw
    available = planners_in_entry(entry)
    if args.planner == 'all':
        requested = available
    else:
        requested = [s.strip() for s in args.planner.split(',') if s.strip()]
        for r in requested:
            if r not in _PLANNER_KEYS:
                sys.exit(f"unknown --planner {r!r}; choose from az, mcts, optimal, all")
    todo = [pl for pl in requested if pl in available]
    if not todo:
        sys.exit(f"none of {requested} are in this entry (has: {available or 'nothing'}).")

    params = _resolve_params(args, grid_path)

    # Meaningful default dir, grouped BY THE PLANS FILE so distinct plan files never
    # collide: "grid_plan_output/<plans_name>/<section>_<grid>_<planners>[_run<r>]".
    # <plans_name> is the --save name (the "_plans" suffix stripped), so visualizing the
    # same grid from eval_..._ns400 vs eval_..._ns800 lands in separate folders. Only an
    # identical re-selection from the SAME file overwrites itself; use --out_dir to keep
    # multiple copies of that.
    if args.out_dir:
        out_dir = Path(args.out_dir)
    else:
        plans_name = re.sub(r'_plans$', '', Path(args.plans).stem)
        plans_name = re.sub(r'[^A-Za-z0-9._-]+', '_', plans_name).strip('_') or 'plans'
        slug = re.sub(r'[^A-Za-z0-9._-]+', '_', chosen_key).strip('_')
        name = f"{slug}_{'-'.join(todo)}"
        if args.run and any(p in ('az', 'mcts') for p in todo):
            name += f"_run{args.run}"
        out_dir = _HERE / 'grid_plan_output' / plans_name / name
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n{'=' * 70}")
    print("  GRID PLAN VISUALIZER (occupancy-grid replay, no pybullet)")
    print(f"{'=' * 70}")
    print(f"  plans:   {args.plans}")
    print(f"  entry:   {chosen_key}")
    print(f"  grid:    {grid_path}")
    print(f"  env:     grid_size={params['grid_size']}  push_width={params['push_width']}  "
          f"stochastic={params['stochastic']}  cov_thresh={params['coverage_thresh']}  "
          f"reward_k={params['reward_k']}")
    print(f"  planners: {', '.join(todo)}   (available: {', '.join(available)})")
    print(f"  out_dir: {out_dir}")
    if params['stochastic']:
        print("  NOTE: stochastic replay is ONE realization (only geometry was saved); "
              f"seeded with --seed {args.seed}.")

    grid, total_occupied = load_grid(grid_path, params['stochastic'])
    env = build_push_env(grid, total_occupied, params)
    pe = env.get_push_env()

    final_frames = []       # one plan overlay per planner, for the side-by-side compare
    for planner in todo:
        pushes, run_used = get_plan_pushes(entry, planner, args.run)
        tuples = [push_tuple(p) for p in pushes]
        run_tag = '' if run_used is None else f" (run {run_used})"
        print(f"\n  ── {planner}{run_tag} — {len(tuples)} pushes ──")
        final_frames.append(_render_one(pe, grid, planner, tuples, params, out_dir, args))

    # side-by-side final-plan comparison when more than one planner was drawn
    _write_compare(final_frames, out_dir, chosen_key)

    print(f"\n  Done. Outputs in {out_dir}\n")


if __name__ == '__main__':
    main()
