#!/usr/bin/env python3
"""
PyBullet evaluation + visualization for push planning — end-to-end, per algorithm.

Based on the pipeline in ``scratchpad_pybullet_v1.ipynb``, but automated over every
planner (AlphaZero det/stoch, MuZero det/stoch, Stochastic MuZero, vanilla MCTS):

    1. Build a physical scene: pebbles arranged as a 1-rectangle pile (the shape the
       1_rect dataset uses), scattered inside the notebook's workspace bounds
       {x:[0.1,0.6], y:[-0.25,0.25]} and left to settle.
    2. Capture the top-down grayscale camera shot + the centre crop  ->  saved PNGs.
    3. Preprocess crop -> binary mask -> occupancy grid  ->  saved PNGs (+ scene_grid.npy).
    4. For EACH algorithm, on that ONE shared grid:
         a. plan a push sequence,
         b. draw the plan on the occupancy grid (same style as the notebook)  -> PNG,
         c. reset the pebbles to the recorded initial scene, execute the pushes in the
            (headless) simulator, and save a GIF of the motion.

Every planner is measured on the SAME scene / grid so the comparison is fair, exactly
like ``compare_all_algorithms.py`` — this script is its visual sibling.

Why the geometry is read from each planner's OWN env (not a shared replay):
    AlphaZero, MuZero and Stochastic-MuZero all now run in ``absolute_actions`` mode (the
    "absact" geometric-action mode: a delta_s index is the ABSOLUTE boundary index of the
    push start, and the s_idx transition differs from vanilla MCTS's offset mode). Only the
    vanilla MCTS gym env still uses offset actions. So a captured action index means a
    *different* push depending on the env's mode. We therefore record (s_before, delta_s,
    theta) per step from the planner's own ``push_env`` and rebuild the world path with that
    same env's transforms; ``build_paths_from_steps`` detects the mode per-env via the
    ``absolute_actions`` attribute, so it stays correct no matter which planners are absact.

Requirements:
    * pybullet (+ the shovel/pebble URDFs under clutter/shovel/urdf) — needed for the scene
      and the GIFs. Runs headless (DIRECT mode); no display required.
    * torch / ding / LightZero — needed only for the neural planners. The vanilla-MCTS arm
      and the plan-on-grid plots work without torch. Use --vanilla_only on a box without it.
    * imageio (preferred) or Pillow — for writing the GIFs.

Usage (run from anywhere; paths are resolved relative to the repo):
    # Everything available — neural ckpts come from compare_all_algorithms.DEFAULT_CKPTS,
    # plus vanilla MCTS. Missing arms (e.g. mz_stoch) are skipped.
    python pybullet_eval_visualizer.py --eval deterministic --vanilla

    # Only vanilla MCTS (no torch needed):
    python pybullet_eval_visualizer.py --vanilla_only

    # Specific arms + explicit checkpoints:
    python pybullet_eval_visualizer.py --algos az_det,stmz --vanilla \
        --az_det data_az/<run>/ckpt/ckpt_best.pth.tar \
        --stmz   data_stochastic_mz/<run>/ckpt/ckpt_best.pth.tar

    # Skip the physics/GIFs, just plan + draw on an EXISTING grid (no pybullet needed):
    python pybullet_eval_visualizer.py --grid path/to/occ_0000.npy --no_sim --vanilla_only

    # Reproduce a saved DIVERSE TEST scene in physics and plan ONLINE on it (needs the
    # scene_NNNN.npz emitted by pybullet_diverse_data_creator with save_scene=True):
    python pybullet_eval_visualizer.py --eval stochastic --vanilla \
        --scene .../diverse_occupancy_grids_gs10_stochastic_test/scene_0042.npz

Outputs land in --out_dir (default: pybullet_eval_output/<timestamp>/, or
pybullet_eval_output/scene_<stem>/ when --scene is used).
"""

from __future__ import annotations

import argparse
import sys
import time
from copy import deepcopy
from datetime import datetime
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use('Agg')            # headless: never try to open a window
import matplotlib.pyplot as plt

# ── path setup ────────────────────────────────────────────────────────────────
_HERE     = Path(__file__).resolve().parent             # clutter/mcts_vanilla_v1/
_PKG_ROOT = _HERE.parents[1]                            # earth_moving/ (package root)
_VANILLA   = _PKG_ROOT / 'clutter' / 'mcts_vanilla_v1'
_SHOVEL   = _PKG_ROOT / 'clutter' / 'shovel'
_LZ_ROOT  = _PKG_ROOT / 'algorithms' / 'LightZero'
_LZ_EVAL  = _LZ_ROOT / 'zoo' / 'earth_moving' / 'push_planning_v1' / 'eval'
for _p in [
    str(_VANILLA),                                       # push_environment_gym_wrapper, preprocess
    str(_SHOVEL),                                        # shovel_env, shovel_controller
    str(_PKG_ROOT / 'algorithms' / 'rl-agents'),         # rl_agents (vanilla MCTS)
    str(_LZ_ROOT),                                        # zoo.* imports (neural planners)
    str(_LZ_EVAL),
]:
    if _p not in sys.path:
        sys.path.insert(0, _p)

# torch-free imports (safe on the Windows box / --vanilla_only)
from preprocess_environment_v1 import PreprocessEnvironment
from push_environment_gym_wrapper import PushEnvironmentGym

# pybullet is optional at import time so --grid/--no_sim planning works without it.
try:
    import pybullet as p
    import pybullet_data  # noqa: F401
    _HAS_PYBULLET = True
except Exception:            # pragma: no cover - depends on the machine
    p = None
    _HAS_PYBULLET = False


# ── constants (mirror scratchpad_pybullet_v1.ipynb) ───────────────────────────
WORKSPACE_BOUNDS = {'x_min': 0.1, 'x_max': 0.6, 'y_min': -0.25, 'y_max': 0.25}
CAM_TARGET   = [0.35, 0.0, 0.0]
CAM_DISTANCE = 0.866
CAM_PIXELS   = 1000
CROP_LO, CROP_HI = 250, 750        # centre crop -> 500x500
SQUARE_SIZE  = 500
ROBOT_BASE   = (-0.1, 0.25)        # robot base in global coords (see notebook Section 4)
BB_SIZE      = 0.5                  # normalized [0,1] grid frame -> physical metres (== PushEnvironment.BB_SIZE)
PEBBLE_SIZE  = 0.02                 # pebble URDF box side in metres (keeps the pile a single thin layer)
SHOVEL_URDF_REL = 'urdf/shovel/shovelFlat.urdf'
PEBBLE_URDF_REL = 'urdf/pebbles/pebbles.urdf'

# The five neural slots + their algo family, matching compare_all_algorithms._SLOTS.
NEURAL_SLOTS = {
    'az_det':   ('AZ-det',   'alphazero'),
    'az_stoch': ('AZ-stoch', 'alphazero'),
    'mz_det':   ('MZ-det',   'muzero'),
    'mz_stoch': ('MZ-stoch', 'muzero'),
    'stmz':     ('STMZ',     'stochastic_muzero'),
}


# ─────────────────────────────────────────────────────────────────────────────
# Eval spec — geometry shared by every planner (kept in sync with the configs)
# ─────────────────────────────────────────────────────────────────────────────

def build_spec(regime: str) -> dict:
    """Grid/push geometry for the chosen regime. Pulled from the MuZero-family config
    when importable (single source of truth for grid_size / push_width / reward_k /
    stochasticity); falls back to the known gs10 defaults otherwise."""
    spec = dict(grid_size=10, push_width=0.2, max_pushes=3, coverage_thresh=0.95,
                reward_k=4.0, stochasticity=(regime == 'stochastic'), regime=regime,
                # enable_angled_shovel MUST be present: compare_all_algorithms._apply_env_spec
                # (called by BOTH plan_alphazero and plan_muzero) reads spec['enable_angled_shovel']
                # by subscript, so a missing key KeyErrors every neural planner. Stochastic-only,
                # env self-gates; default off (matches the current flat-blade configs).
                enable_angled_shovel=False)
    mod = ('push_planning_v1_stochastic_muzero_config' if regime == 'stochastic'
           else 'push_planning_v1_muzero_config')
    try:
        import importlib
        cfg = importlib.import_module(
            f'zoo.earth_moving.push_planning_v1.config.{mod}').main_config
        env = cfg.env
        spec.update(
            grid_size=int(env.grid_size),
            push_width=float(env.push_width),
            max_pushes=int(env.max_pushes),          # diverse stochastic set = 5 (mp3 caps unsolved)
            coverage_thresh=float(env.coverage_thresh),
            reward_k=float(env.get('reward_k', 4.0)),
            stochasticity=bool(env.get('stochasticity', regime == 'stochastic')),
            enable_angled_shovel=bool(env.get('enable_angled_shovel', False)),
        )
    except Exception as e:
        print(f"  [spec] config import failed ({type(e).__name__}: {e}); using gs10 defaults")
    return spec


def boundary_points(grid_size: int):
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
    )


# ─────────────────────────────────────────────────────────────────────────────
# 1. Scene: a 1-rectangle pile of pebbles inside the workspace bounds
# ─────────────────────────────────────────────────────────────────────────────

def generate_1rect_positions(rng, n_pebbles, bounds,
                             length_range=(0.2, 0.8), width_range=(0.05, 0.1),
                             margin=0.02) -> np.ndarray:
    """World (x, y) positions of a single oriented-rectangle pile, mirroring
    ``single_rect_det_data_creator.generate_oriented_rect_particles``: an oriented
    rectangle sampled in the normalized [0,1]^2 grid frame with the SAME length /
    width / angle ranges the 1_rect dataset uses, then mapped into the physical
    workspace bounds.

    Particles that fall OUTSIDE the [0,1]^2 grid box are DROPPED — exactly like the
    data creator, where out-of-box particles just don't register in the grid
    (``_world_to_grid`` returns None). The old version *clipped* them onto the
    border instead, which smeared the pile into a dense edge line, widened it past
    the sampled ``width``, and left pebbles sitting on the workspace boundary (so
    they looked like escapees that were never removed). Dropping keeps the same
    rectangular footprint and width as the grids the models trained on.

    The pile is also capped to a SINGLE thin layer. The sampled rect width is
    0.05-0.10 normalized = 0.025-0.05 m physical = only ~1-2 pebble-widths (each
    pebble is a 2 cm box), so a rect that narrow can hold only a handful of pebbles
    per row. Dropping ``n_pebbles`` of them in regardless made them mound up and
    roll sideways, so the settled occupancy footprint came out WIDER than the shovel
    (2 cells). We therefore keep at most ~one pebble per (1.3*pebble)^2 of rect area
    so pebbles rarely overlap on settling and the footprint stays ~1 cell wide."""
    angle_options = np.linspace(0.0, np.pi, 9)
    length = float(rng.uniform(*length_range))
    width  = float(rng.uniform(*width_range))
    angle  = float(rng.choice(angle_options))
    center = rng.uniform(0.0, 1.0, size=2)

    d    = np.array([np.cos(angle), np.sin(angle)])
    perp = np.array([-d[1], d[0]])

    # Single-layer cap: rect area (in m^2) / footprint of one non-overlapping pebble.
    phys_area   = (length * BB_SIZE) * (width * BB_SIZE)
    layer_cap   = max(8, int(phys_area / (1.3 * PEBBLE_SIZE) ** 2))
    n_keep      = min(int(n_pebbles), layer_cap)

    # Over-sample the rectangle, then keep only the points that land inside the box
    # (a small margin keeps pebbles off the very boundary). If the rectangle sticks
    # out of the box we simply keep fewer pebbles — the same partial-rect piles the
    # dataset contains — rather than crushing the strays onto the edge.
    pool = max(4 * n_keep, 256)
    t    = rng.uniform(-length / 2.0, length / 2.0, pool)
    s    = rng.uniform(-width / 2.0,  width / 2.0,  pool)
    norm = center + np.outer(t, d) + np.outer(s, perp)
    inside = np.all((norm >= margin) & (norm <= 1.0 - margin), axis=1)
    norm = norm[inside][:n_keep]

    xw = bounds['x_min'] + norm[:, 0] * (bounds['x_max'] - bounds['x_min'])
    yw = bounds['y_min'] + norm[:, 1] * (bounds['y_max'] - bounds['y_min'])
    return np.stack([xw, yw], axis=1)


def load_rect_pebbles(physics_env, positions, pebble_urdf, rng,
                      drop_z=0.05, settle_steps=240):
    """Drop pebble bodies at the given (x, y) world positions and let them settle.
    Uses p.stepSimulation directly so no body is removed mid-run (needed so the scene
    can be reset between algorithms)."""
    ids = []
    for (x, y) in positions:
        quat = p.getQuaternionFromEuler([0, 0, float(rng.uniform(0, 2 * np.pi))])
        ids.append(p.loadURDF(pebble_urdf, [float(x), float(y), drop_z], quat))
    for _ in range(settle_steps):
        p.stepSimulation()
    physics_env.pebble_ids = ids
    physics_env.remove_out_of_bounds_pebbles()             # drop escapees once, up front
    return physics_env.pebble_ids


def write_matched_shovel_urdf(push_width, out_dir):
    """Write a copy of shovelFlat.urdf whose flat blade matches the planner's push_width.

    The stock shovelFlat.urdf EE_link blade box is ``1e-2 2e-1 5e-2`` -> 0.20 m WIDE.
    But the planners treat ``push_width`` as a NORMALIZED value in the [0,1] grid frame,
    i.e. ``push_width * BB_SIZE`` metres physically: 0.2 * 0.5 = 0.10 m. So the stock
    blade is TWICE the swath the policies were trained for — in the GIF the shovel would
    clear a band 2x wider than the plan drawn on the grid. We patch ONLY the EE_link box
    (both the <visual> and <collision> copies) to the matched physical width and load that
    copy from ``out_dir``, leaving the shared URDF (used by the notebook) untouched.

    Returns (patched_urdf_path, physical_blade_width_m)."""
    src = (_SHOVEL / SHOVEL_URDF_REL).read_text(encoding='utf-8')
    phys_w = float(push_width) * BB_SIZE
    stock_box = '<box size="1e-2 2e-1 5e-2"/>'
    if stock_box not in src:
        print("  [shovel] WARNING: stock EE blade box not found in URDF; loading unmatched shovel")
        return str(_SHOVEL / SHOVEL_URDF_REL), 0.2
    patched = src.replace(stock_box, f'<box size="1e-2 {phys_w:g} 5e-2"/>')
    dst = Path(out_dir) / 'shovel_matched.urdf'
    dst.write_text(patched, encoding='utf-8')
    return str(dst), phys_w


def setup_scene(spec, args, out_dir):
    """Connect headless pybullet, load the (width-matched) shovel + a 1-rect pebble pile,
    settle, and return (physics_env, controller, initial_poses, pebble_ids, pebble_urdf).

    ``initial_poses`` is a plain list of settled (pos, orn) tuples (NOT keyed by body id):
    the scene is rebuilt from scratch for every planner (see ``reset_scene``) so that
    pebbles pushed out of the workspace can be physically deleted mid-run without losing
    the ability to restore the identical starting pile for the next planner."""
    if not _HAS_PYBULLET:
        sys.exit("pybullet is not importable — cannot build the physical scene. "
                 "Install pybullet, or use --grid <occ.npy> --no_sim to plan without it.")
    from shovel_env import ShovelEnvironment

    physics_env = ShovelEnvironment(working_area_bounds=WORKSPACE_BOUNDS, gui=False)
    shovel_urdf, phys_w = write_matched_shovel_urdf(spec['push_width'], out_dir)
    physics_env.initialize_environment(shovel_urdf)
    controller = physics_env.controller
    print(f"  shovel: blade width matched to push_width={spec['push_width']} -> {phys_w:.3f} m "
          f"physical (stock URDF blade is 0.20 m = 2x the planned swath)")

    pebble_urdf = str(_SHOVEL / PEBBLE_URDF_REL)
    rng = np.random.default_rng(args.seed)
    positions = generate_1rect_positions(rng, args.n_pebbles, WORKSPACE_BOUNDS)
    load_rect_pebbles(physics_env, positions, pebble_urdf, rng)
    print(f"  scene: {len(physics_env.pebble_ids)} pebbles settled in bounds")

    # Record the settled poses so every algorithm starts from the identical scene.
    pebble_ids = list(physics_env.pebble_ids)
    initial_poses = [p.getBasePositionAndOrientation(pid) for pid in pebble_ids]
    return physics_env, controller, initial_poses, pebble_ids, pebble_urdf


def setup_scene_from_saved(spec, args, out_dir, scene_path):
    """Reproduce a SAVED diverse test scene (scene_NNNN.npz from pybullet_diverse_data_creator
    with save_scene=True) in physics, then hand it to the SAME online pipeline setup_scene
    feeds. Instead of scattering a random 1-rect pile, each saved pebble body is reloaded at
    its exact settled (x, y, z) + yaw with its own size-variant URDF, so the reproduced layout
    equals the very scene that produced occ_NNNN.npy — the planners then plan ONLINE on the
    grid captured from it. Signature/return matches setup_scene so main() branches with no other
    change; ``pebble_urdf`` is returned as a PER-PEBBLE list (mixed sizes) for reset_scene.
    """
    if not _HAS_PYBULLET:
        sys.exit("pybullet is not importable — cannot reproduce the physical scene. "
                 "Install pybullet, or use --grid <occ.npy> --no_sim to plan without it.")
    from shovel_env import ShovelEnvironment
    # The size-variant pebble-URDF writer lives in the data creator; import it lazily (its module
    # top-level pulls cv2) so the normal --vanilla_only path stays importable without cv2.
    _ALPHAZERO = _PKG_ROOT / 'clutter' / 'alphazero'
    if str(_ALPHAZERO) not in sys.path:
        sys.path.insert(0, str(_ALPHAZERO))
    from pybullet_diverse_data_creator import write_pebble_variant

    # --scene expects a physics-scene ARCHIVE: scene_NNNN.npz (positions/sizes/yaws), the sibling
    # pybullet_diverse_data_creator writes next to occ_NNNN.npy when save_scene=True. If --scene is
    # pointed at the bare occupancy grid occ_NNNN.npy instead, np.load returns a plain ndarray (no
    # .files) and data['positions'] IndexErrors — so auto-redirect to the sibling scene_NNNN.npz
    # when it exists (that is the scene occ_NNNN.npy was captured from), else fail with a message
    # that points at the two real options (grid-only planning via --grid, or the .npz).
    scene_path = Path(scene_path)
    data = np.load(scene_path)
    if not hasattr(data, 'files'):                    # bare .npy occupancy grid, not an .npz archive
        sib = scene_path.with_name(scene_path.name.replace('occ_', 'scene_')).with_suffix('.npz')
        if scene_path.name.startswith('occ_') and sib.is_file():
            print(f"  [scene] {scene_path.name} is a raw occupancy grid; "
                  f"reproducing from its sibling scene {sib.name}")
            scene_path = sib
            data = np.load(scene_path)
        else:
            sys.exit(
                f"--scene expects a physics-scene archive (scene_NNNN.npz with positions/sizes/yaws), "
                f"but '{scene_path.name}' is a bare occupancy grid. Either plan on the grid WITHOUT "
                f"physics with  --grid {scene_path.name}  (no sim/GIF), or point --scene at the "
                f"scene_NNNN.npz saved beside it (the dataset must be built with save_scene=True).")
    missing = [k for k in ('positions', 'sizes') if k not in data.files]
    if missing:
        sys.exit(f"--scene archive {scene_path.name} is missing required key(s) {missing}; expected a "
                 f"scene_NNNN.npz from pybullet_diverse_data_creator (save_scene=True).")
    positions = np.asarray(data['positions'], dtype=float)                       # (M, 3) settled xyz
    sizes     = np.asarray(data['sizes'], dtype=float)                           # (M,)   cube side (m)
    yaws      = np.asarray(data['yaws'], dtype=float) if 'yaws' in data.files \
        else np.zeros(len(positions))
    if len(positions) == 0:
        sys.exit(f"saved scene {Path(scene_path).name} has no pebbles")
    # Warn (don't fail) if the saved scene's regime doesn't match --eval, since the planners'
    # grid binarization / reward_k come from --eval and should match how the grid was made.
    if 'grid_size' in data.files and int(data['grid_size']) != int(spec['grid_size']):
        print(f"  [scene] WARNING: saved grid_size={int(data['grid_size'])} != "
              f"--eval grid_size={spec['grid_size']}")
    if 'stochastic' in data.files and bool(data['stochastic']) != bool(spec['stochasticity']):
        print(f"  [scene] WARNING: saved stochastic={bool(data['stochastic'])} != "
              f"--eval stochasticity={spec['stochasticity']} (pass the matching --eval)")

    physics_env = ShovelEnvironment(working_area_bounds=WORKSPACE_BOUNDS, gui=False)
    shovel_urdf, phys_w = write_matched_shovel_urdf(spec['push_width'], out_dir)
    physics_env.initialize_environment(shovel_urdf)
    controller = physics_env.controller
    print(f"  shovel: blade width matched to push_width={spec['push_width']} -> {phys_w:.3f} m "
          f"physical (stock URDF blade is 0.20 m = 2x the planned swath)")

    # One URDF per distinct pebble side (only 6 possible), cached; identical to the creator's
    # bodies (same dark rgba so the grayscale threshold still detects them) so the reproduced
    # top-view — hence the captured occupancy grid — matches occ_NNNN.npy.
    urdf_dir = Path(out_dir) / 'pebble_urdf'
    urdf_dir.mkdir(parents=True, exist_ok=True)
    variant_cache = {}

    def _variant_for(side):
        key = round(float(side), 4)
        if key not in variant_cache:
            variant_cache[key] = write_pebble_variant(float(side), urdf_dir)
        return variant_cache[key]

    id_to_urdf = {}
    for (x, y, z), side, yaw in zip(positions, sizes, yaws):
        up = _variant_for(side)
        quat = p.getQuaternionFromEuler([0, 0, float(yaw)])
        pid = p.loadURDF(up, [float(x), float(y), float(z)], quat)
        # Same per-body dynamics the creator used (high lateral friction, zero restitution) so
        # the bodies — already at their settled rest height — barely move during the short settle.
        p.changeDynamics(pid, -1, lateralFriction=1.0, spinningFriction=0.01,
                         rollingFriction=0.01, restitution=0.0,
                         linearDamping=0.05, angularDamping=0.05)
        id_to_urdf[pid] = up
    physics_env.pebble_ids = list(id_to_urdf.keys())
    for _ in range(20):
        p.stepSimulation()
    physics_env.remove_out_of_bounds_pebbles()             # drop any that drifted out (usually none)

    # Rebuild the aligned (poses, urdfs) from the SURVIVING bodies so reset_scene reloads each
    # pebble with its own size-variant URDF in the same order.
    pebble_ids    = list(physics_env.pebble_ids)
    pebble_urdf   = [id_to_urdf[pid] for pid in pebble_ids]     # per-pebble URDF list (mixed sizes)
    initial_poses = [p.getBasePositionAndOrientation(pid) for pid in pebble_ids]
    print(f"  scene: {len(pebble_ids)} pebbles reproduced from {Path(scene_path).name} "
          f"(sizes {sizes.min() * 100:.1f}-{sizes.max() * 100:.1f} cm)")
    return physics_env, controller, initial_poses, pebble_ids, pebble_urdf


def _report_scene_fidelity(occ_grid, scene_path, spec):
    """Print how closely the reproduced occupancy grid matches the sibling occ_NNNN.npy the
    scene was saved from — a quick check on the physics reproduction. No-op if the sibling
    grid isn't found (e.g. the .npz was copied out of its data dir)."""
    sp  = Path(scene_path)
    sib = sp.with_name(sp.name.replace('scene_', 'occ_')).with_suffix('.npy')
    if not sib.is_file():
        return
    try:
        saved = np.asarray(np.load(sib), dtype=float)
    except Exception:
        return
    a = np.asarray(occ_grid, dtype=float)
    if a.shape != saved.shape:
        print(f"  scene fidelity: shape mismatch (reproduced {a.shape} vs saved {saved.shape})")
        return
    if spec['stochasticity']:
        occ_agree = float(np.mean((a > 0.01) == (saved > 0.01)))
        mad       = float(np.mean(np.abs(a - saved)))
        print(f"  scene fidelity vs {sib.name}: occupied-cell match {occ_agree * 100:.1f}%  "
              f"mean|Δdensity|={mad:.3f}")
    else:
        agree = float(np.mean((a > 0.5) == (saved > 0.5)))
        print(f"  scene fidelity vs {sib.name}: {agree * 100:.1f}% of cells match "
              f"({int(round(agree * a.size))}/{a.size})")


def reset_scene(initial_poses, pebble_urdf, current_pebble_ids, robot_id, controller):
    """Rebuild the starting scene for the next planner: physically delete whatever pebbles
    are currently in the sim (some were removed mid-run when they left the workspace) and
    RELOAD fresh pebble bodies at the recorded settled poses, then home the robot.

    Reloading (rather than teleporting the same bodies back) is what makes it safe to
    ``p.removeBody`` escapees during execution — the correct physics — while still giving
    each planner the identical pile. Returns the new pebble id list.

    ``pebble_urdf`` may be a single path (the 1-rect pile: one stock pebble URDF) OR a list
    of paths aligned 1:1 with ``initial_poses`` (a saved diverse scene, whose pebbles are
    MIXED sizes — each pose reloads its own size-variant URDF so the reset pile matches)."""
    for pid in current_pebble_ids:
        try:
            p.removeBody(pid)
        except p.error:
            pass

    joints = [controller.joint_x_idx, controller.joint_y_idx, controller.joint_theta_idx]
    for j in joints:
        p.resetJointState(robot_id, j, 0.0)
    p.setJointMotorControlArray(robot_id, joints, p.POSITION_CONTROL,
                                targetPositions=[0.0, 0.0, 0.0], forces=[1e4] * 3)
    for _ in range(20):
        p.stepSimulation()

    # Reload the pile at its recorded settled poses (robot already homed, so it can't
    # knock the fresh pebbles). A few steps let contacts register without drift.
    urdfs = pebble_urdf if isinstance(pebble_urdf, (list, tuple)) \
        else [pebble_urdf] * len(initial_poses)
    ids = [p.loadURDF(u, list(pos), list(orn))
           for u, (pos, orn) in zip(urdfs, initial_poses)]
    for _ in range(3):
        p.stepSimulation()
    return ids


# ─────────────────────────────────────────────────────────────────────────────
# 2-3. Camera -> crop -> mask -> occupancy grid
# ─────────────────────────────────────────────────────────────────────────────

def capture_grid(controller, spec, out_dir):
    """Top-view -> crop -> binary mask -> occupancy grid. Saves the 4 images and returns
    (occ_grid, total_occupied)."""
    top = controller.get_top_view(pixel_width=CAM_PIXELS, pixel_height=CAM_PIXELS,
                                  camera_target_pos=CAM_TARGET, camera_distance=CAM_DISTANCE)
    cropped = top[CROP_LO:CROP_HI, CROP_LO:CROP_HI, :]     # central 500x500 = the workspace
    # Render exactly like scratchpad_pybullet_v1.ipynb (grayscale, titled) instead of a
    # raw cv2 dump, so the saved snapshots match the notebook cells.
    _save_topview(top[:, :, 0], out_dir / '01_topview.png', 'Top-view Workspace Snapshot')
    _save_topview(cropped[:, :, 0], out_dir / '02_topview_cropped.png',
                  'Top-view Workspace Snapshot (cropped)')

    gs = spec['grid_size']
    preprocess = PreprocessEnvironment(
        boundary_points=boundary_points(gs), push_width=spec['push_width'],
        stochasticity=spec['stochasticity'], grid_size=gs,
        binary_grid=not spec['stochasticity'],
    )
    mask = preprocess.transform_pybullet_image_to_binary_mask(
        top, rect_size=(CAM_PIXELS, CAM_PIXELS), square_size=SQUARE_SIZE, debug=False)
    occ_grid, total_occupied = preprocess.transform_pybullet_image_to_grid(
        top, rect_size=(CAM_PIXELS, CAM_PIXELS), square_size=SQUARE_SIZE, debug=False)

    _save_image(mask, out_dir / '03_binary_mask.png', title='Binary mask', origin='upper')
    # Same occupancy-grid renderer the notebook / data creator use (grid lines, cell
    # values, boundary); the per-planner path_*.png plots reuse the planner's own
    # push_env.draw_grid_environment so every grid image shares this one format.
    preprocess.draw_grid_environment(occ_grid, save_path=str(out_dir / '04_occupancy_grid.png'))
    print(f"  grid: {gs}x{gs}  occupied={float(total_occupied):.2f}")
    return occ_grid, float(total_occupied)


def _save_image(img, path, title='', origin='upper'):
    plt.figure(figsize=(5, 5))
    plt.imshow(img, cmap='gray', origin=origin)
    plt.title(title)
    plt.axis('off')
    plt.tight_layout(pad=0.2)
    plt.savefig(path, dpi=120)
    plt.close()


def _save_topview(img_gray, path, title):
    """Save a grayscale top-view exactly as scratchpad_pybullet_v1.ipynb displays it."""
    plt.figure(figsize=(6, 6))
    plt.imshow(img_gray, cmap='gray')
    plt.title(title)
    plt.axis('off')
    plt.tight_layout(pad=0.2)
    plt.savefig(path, dpi=120)
    plt.close()


# ─────────────────────────────────────────────────────────────────────────────
# 4a. Planners -> a list of steps [(s_before, delta_s, theta), ...] + summary
# ─────────────────────────────────────────────────────────────────────────────

def _summary_from_info(info: dict) -> dict:
    return dict(
        coverage=float(info.get('final_coverage', 0.0)),
        num_pushes=int(info.get('num_pushes_used', 0)),
        path_length=float(info.get('total_path_length', 0.0)),
        success=float(info.get('success', 0.0)),
        episode_return=float(info.get('eval_episode_return', 0.0)),
    )


def plan_vanilla(occ_grid, spec, sims):
    """Vanilla MCTS on the gym env (offset actions). Returns (steps, push_env, summary)."""
    from rl_agents.agents.tree_search.mcts import MCTSAgent

    grid = occ_grid
    total_occupied = float(np.count_nonzero(grid) if grid.dtype == bool else np.sum(grid))
    bp = boundary_points(spec['grid_size'])
    n = len(bp)
    # The stochastic push draws n_moved ~ binomial(density * total_pixels_in_cell, p). WITHOUT
    # total_pixels_in_cell the constructor defaults it to 0, so every density = n/0 = nan (the
    # "RuntimeWarning: invalid value encountered in divide" tell) and the swept cells are simply
    # cleared — a PERFECT DETERMINISTIC clear (zero variance, cov=1.000), NOT the stochastic
    # dynamics AZ/MZ face. Derive it exactly like the neural env / compare_all_algorithms.build_gym_env
    # ((square_size // grid_size)**2 = 2500 for 500/10) so Vanilla is scored under the same noise.
    ratio = max(SQUARE_SIZE // int(spec['grid_size']), 1)
    env = PushEnvironmentGym(
        boundary_points=bp,
        delta_s_options=list(range(-n // 2, n // 2)),
        theta_options=list(np.linspace(0, np.pi, 9)),
        push_width=spec['push_width'], initial_pos=0, max_pushes=spec['max_pushes'],
        coverage_thresh=spec['coverage_thresh'], occupancy_grid=grid,
        total_occupied=total_occupied, total_pixels_in_cell=float(ratio * ratio),
        grid_size=spec['grid_size'],
        stochasticity=spec['stochasticity'],
        # angled shovel is stochastic-only; env ignores it under deterministic dynamics (parity
        # with compare_all_algorithms.build_gym_env). Off in the current flat-blade configs.
        enable_angled_shovel=spec.get('enable_angled_shovel', False),
    )
    env.push_env.k = spec['reward_k']
    agent = MCTSAgent(env, config=dict(horizon=spec['max_pushes'], episodes=sims,
                                       gamma=1.0, max_depth=spec['max_pushes'], temperature=50))
    state, _ = env.reset()
    push_env = env.get_push_env()
    steps, done = [], False
    while not done:
        s_before = int(push_env.current_state['s_idx'])
        action = agent.act(state)
        _entry = push_env.action_space[action]                       # (ds, th) or (ds, th, shovel)
        delta_s, theta = _entry[0], _entry[1]
        shovel = _entry[2] if len(_entry) > 2 else getattr(push_env, 'shovel_type', 'flat')
        steps.append((s_before, delta_s, float(theta), shovel))
        state, _, done, _, _ = env.step(action)

    cov = float(push_env.compute_coverage(state['grid_mask']))
    summary = dict(coverage=cov, num_pushes=int(state['num_pushes']),
                   path_length=float(state['length']),
                   success=float(cov >= spec['coverage_thresh']),
                   episode_return=float(push_env.get_terminal_reward(state, state, cov)))
    return steps, push_env, summary


def plan_alphazero(ckpt, grid_path, spec, num_simulations):
    """AlphaZero closed-loop episode; geometry read from the env's own push_env."""
    from easydict import EasyDict
    from zoo.earth_moving.push_planning_v1.eval.compare_all_algorithms import load_az_policy
    from zoo.earth_moving.push_planning_v1.envs.push_planning_v1_lightzero_env import PushLightZeroEnv

    policy, base_env_cfg = load_az_policy(str(ckpt), spec, num_simulations)
    cfg = EasyDict(deepcopy(base_env_cfg))
    cfg.initial_grid_path = str(grid_path)
    cfg.multi_initial_grids_path = None
    env = PushLightZeroEnv(cfg)

    obs = env.reset()
    policy.reset([0])
    steps, done, ts = [], False, None
    while not done:
        s_before = int(env.push_env.current_state['s_idx'])
        out = policy.forward({0: obs})
        action = int(out[0]['action'])
        _entry = env.push_env.action_space[action]                   # (ds, th) or (ds, th, shovel)
        delta_s, theta = _entry[0], _entry[1]
        shovel = _entry[2] if len(_entry) > 2 else getattr(env.push_env, 'shovel_type', 'flat')
        steps.append((s_before, delta_s, float(theta), shovel))
        ts = env.step(action)
        obs, done = ts.obs, ts.done
    return steps, env.push_env, _summary_from_info(ts.info)


def plan_muzero(ckpt, grid_path, spec, num_simulations):
    """MuZero / Stochastic MuZero closed-loop episode (GameSegment inference path);
    geometry read from the env's own push_env (respects absolute_actions)."""
    import torch
    from easydict import EasyDict
    from lzero.mcts.buffer.game_segment import GameSegment
    from lzero.mcts.utils import prepare_observation
    from zoo.earth_moving.push_planning_v1.eval.push_planning_v1_evaluate_muzero import (
        load_policy as load_mz_policy, find_saved_config)
    from zoo.earth_moving.push_planning_v1.eval.compare_all_algorithms import _apply_env_spec
    from zoo.earth_moving.push_planning_v1.envs.push_planning_v1_muzero_lightzero_env import PushMuZeroEnv

    cfg_path = find_saved_config(Path(ckpt))
    if cfg_path is None:
        raise RuntimeError(f"no total_config.py next to {ckpt}; MuZero eval needs the run's saved config")
    policy, cfg, _algo = load_mz_policy(str(ckpt), num_simulations, config_path=str(cfg_path))
    policy_cfg = cfg.policy

    base = EasyDict(deepcopy(cfg.env))
    _apply_env_spec(base, spec)
    base.multi_initial_grids_path = None
    base.initial_grid_path = str(grid_path)
    env = PushMuZeroEnv(base)

    obs = env.reset()
    game_segment = GameSegment(env.action_space,
                               game_segment_length=policy_cfg.game_segment_length, config=policy_cfg)
    game_segment.reset([np.array(obs['observation']) for _ in range(policy_cfg.model.frame_stack_num)])
    action_mask = np.array(obs['action_mask'])
    to_play = np.array(obs['to_play'])
    device = policy_cfg.device

    policy.reset([0])
    steps, done, ts = [], False, None
    while not done:
        s_before = int(env.push_env.current_state['s_idx'])
        stack_obs = game_segment.get_obs()
        stack_obs = prepare_observation([stack_obs], policy_cfg.model.model_type)
        stack_obs = torch.from_numpy(stack_obs).float().to(device)
        out = policy.forward(stack_obs, [action_mask], [to_play], ready_env_id={0})
        action = int(out[0]['action'])
        _entry = env.push_env.action_space[action]                   # (ds, th) or (ds, th, shovel)
        delta_s, theta = _entry[0], _entry[1]
        shovel = _entry[2] if len(_entry) > 2 else getattr(env.push_env, 'shovel_type', 'flat')
        steps.append((s_before, delta_s, float(theta), shovel))
        ts = env.step(action)
        obs, done = ts.obs, ts.done
        game_segment.append(action, np.array(obs['observation']), float(ts.reward),
                            action_mask, to_play, -1)
        action_mask = np.array(obs['action_mask'])
        to_play = np.array(obs['to_play'])
        if done:
            policy.reset([0])
    return steps, env.push_env, _summary_from_info(ts.info)


# ─────────────────────────────────────────────────────────────────────────────
# 4b. steps -> normalized/global world path (using the planner's own push_env)
# ─────────────────────────────────────────────────────────────────────────────

def build_paths_from_steps(push_env, steps):
    """Rebuild the push path exactly as scratchpad_pybullet_v1.ipynb does, but using the
    planner's own push_env so absolute/offset action modes are both correct.

    Returns (global_path, pushes, normed_path) where
      global_path : list of (np.array([x, y]) in global coords, alpha) waypoints
      pushes      : list of (normed_start_point, direction) for drawing on the grid
      normed_path : list of np.array([x, y]) in normed [0,1] coords — the SAME waypoints
                    as global_path but before the ->global transform, so the shovel travel
                    trajectory can be drawn on top of the occupancy grid.

    The first waypoint is boundary index ``s0`` — for every planner that is 0
    (``initial_pos=0``), i.e. the shovel's fixed home corner. After each push the env
    sets s_idx to the boundary point nearest the push END (apply_push), and we read
    ``s_before`` fresh each step, so the path continues from where the last push finished
    — it does NOT reset to s=0 between pushes.
    """
    absact = bool(getattr(push_env, 'absolute_actions', False))
    s0 = steps[0][0] if steps else 0
    alpha = 0.0

    ns = push_env.transform_s_to_normed_world(s0)
    global_path = [(push_env.transform_normed_world_to_global(ns), alpha)]
    normed_path = [np.asarray(ns, dtype=float)]
    pushes = []

    for step in steps:
        s_before, delta_s, theta = step[0], step[1], step[2]
        shovel = step[3] if len(step) > 3 else None          # per-push blade (angled-shovel actions)
        # travel corners between s_before and the push start (may cross box corners)
        if absact:
            new_idx = push_env._resolve_push_start_idx(s_before, delta_s)
            corner_delta = new_idx - s_before          # offset find_boundry_corners expects
        else:
            corner_delta = delta_s
        c1, c2 = push_env.find_boundry_corners_in_ds_path(s_before, corner_delta)
        if c1 is not None:
            global_path.append((push_env.transform_normed_world_to_global(c1), alpha))
            normed_path.append(np.asarray(c1, dtype=float))
        if c2 is not None:
            global_path.append((push_env.transform_normed_world_to_global(c2), alpha))
            normed_path.append(np.asarray(c2, dtype=float))

        # the push itself (updates alpha to the push orientation)
        start_n, end_n, alpha = push_env.transform_push_to_normed_world(s_before, delta_s, theta)
        start_g, end_g, alpha_g = push_env.transform_push_to_global_world(s_before, delta_s, theta)
        global_path.append((start_g, alpha_g))
        global_path.append((end_g, alpha_g))
        normed_path.append(np.asarray(start_n, dtype=float))
        normed_path.append(np.asarray(end_n, dtype=float))
        pushes.append((start_n, np.array([np.cos(alpha), np.sin(alpha)]), shovel))

    return global_path, pushes, normed_path


def global_path_to_robot(global_path):
    """Global (x, y, alpha) waypoints -> robot-base targets [x, y, yaw] (notebook Section 4)."""
    out = []
    for point, alpha in global_path:
        xr = float(point[0]) - ROBOT_BASE[0]
        yr = float(point[1]) - ROBOT_BASE[1]
        yaw = (float(alpha) + np.pi) % (2 * np.pi) - np.pi
        out.append([xr, yr, yaw])
    return out


# ─────────────────────────────────────────────────────────────────────────────
# 4c. Execute in simulation + capture GIF frames
# ─────────────────────────────────────────────────────────────────────────────

def _render_rgb(width, height):
    view = p.computeViewMatrixFromYawPitchRoll(CAM_TARGET, CAM_DISTANCE, 0, -90.0, 0, 2)
    proj = p.computeProjectionMatrixFOV(60, 1, 0.1, 20)
    img = p.getCameraImage(width, height, viewMatrix=view, projectionMatrix=proj,
                           shadow=1, lightDirection=[1, 1, 1])
    rgb = np.reshape(np.array(img[2], dtype=np.uint8), (img[1], img[0], 4))[:, :, :3]
    return rgb.copy()


def _move_to_capturing(controller, robot_id, target, frames, gcfg):
    """Proportional velocity control toward one target (mirrors ShovelController's
    apply_cartesian_control_velocity_mode), capturing frames every few steps.

    Two budgets keep the GIF COMPLETE rather than freezing partway through the plan:
      * a PER-SEGMENT cap (``max_seg_frames``) so one slow segment (e.g. a near-pi yaw
        rotation, ~6 s at 0.5 rad/s) cannot swallow the whole frame budget and starve
        the later pushes of any frames;
      * the segment's FINAL frame is ALWAYS captured (not gated by the global cap), so
        every push end / travel target is guaranteed to appear even near budget.
    """
    joints = [controller.joint_x_idx, controller.joint_y_idx, controller.joint_theta_idx]
    forces = [min(controller.joint_limits[j]['max_force'], gcfg['max_force']) for j in joints]
    tx, ty, tth = target
    seg_start = len(frames)
    for step in range(gcfg['max_steps']):
        x, y, th, _ = controller.get_current_cartesian_state()
        ex, ey = tx - x, ty - y
        eth = np.arctan2(np.sin(tth - th), np.cos(tth - th))
        if np.hypot(ex, ey) < gcfg['tolerance'] and abs(eth) < np.radians(1):
            break
        vel = [np.clip(ex, -gcfg['max_velocity'], gcfg['max_velocity']),
               np.clip(ey, -gcfg['max_velocity'], gcfg['max_velocity']),
               np.clip(eth, -gcfg['max_velocity'], gcfg['max_velocity'])]
        p.setJointMotorControlArray(robot_id, joints, p.VELOCITY_CONTROL,
                                    targetVelocities=vel, forces=forces)
        p.stepSimulation()
        seg_frames = len(frames) - seg_start
        if (step % gcfg['capture_every'] == 0 and len(frames) < gcfg['max_frames']
                and seg_frames < gcfg['max_seg_frames']):
            frames.append(_render_rgb(gcfg['res'], gcfg['res']))
    # Always show where this segment ended (unconditional — a handful of extra frames
    # over the global cap is fine and guarantees the plan is drawn to completion).
    frames.append(_render_rgb(gcfg['res'], gcfg['res']))


def _remove_out_of_bounds(bounds, pebble_ids):
    """Physically DELETE pebbles that have left the workspace (``p.removeBody``), mirroring
    ``ShovelEnvironment.remove_out_of_bounds_pebbles`` — the same physics the environment
    uses at train time. This is safe here (rather than teleporting them out of view)
    because the scene is rebuilt from scratch for every planner: ``reset_scene`` reloads
    the original pile, so a deleted pebble is gone only for the CURRENT run. Returns the
    surviving id list so the caller can keep pruning across pushes."""
    if not bounds or not pebble_ids:
        return list(pebble_ids) if pebble_ids else []
    survivors = []
    for pid in pebble_ids:
        try:
            (x, y, z), _ = p.getBasePositionAndOrientation(pid)
        except p.error:
            continue
        if bounds['x_min'] <= x <= bounds['x_max'] and bounds['y_min'] <= y <= bounds['y_max']:
            survivors.append(pid)
        else:
            try:
                p.removeBody(pid)
            except p.error:
                pass
    return survivors


def execute_and_capture(controller, robot_id, robot_positions, gcfg, bounds=None, pebble_ids=None):
    frames = [_render_rgb(gcfg['res'], gcfg['res'])]         # initial scene
    ids = list(pebble_ids) if pebble_ids else []
    for target in robot_positions:
        _move_to_capturing(controller, robot_id, target, frames, gcfg)
        ids = _remove_out_of_bounds(bounds, ids)            # physically delete pushed-out pebbles
    # Hold on the final cleared scene so the GIF ends on the completed plan rather than
    # cutting off the instant the shovel stops.
    for _ in range(max(0, gcfg.get('hold_frames', 0))):
        frames.append(_render_rgb(gcfg['res'], gcfg['res']))
    return frames, ids


def save_gif(frames, path, fps):
    try:
        import imageio.v2 as imageio
        imageio.mimsave(str(path), frames, fps=fps)
    except Exception:
        from PIL import Image
        imgs = [Image.fromarray(f) for f in frames]
        imgs[0].save(str(path), save_all=True, append_images=imgs[1:],
                     duration=int(1000 / fps), loop=0)


# ─────────────────────────────────────────────────────────────────────────────
# Checkpoint resolution (reuse compare_all_algorithms.DEFAULT_CKPTS)
# ─────────────────────────────────────────────────────────────────────────────

def resolve_neural_ckpt(slot, cli_value, use_defaults):
    from zoo.earth_moving.push_planning_v1.eval.compare_all_algorithms import resolve_ckpt
    return resolve_ckpt(slot, cli_value, use_defaults)


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--eval', choices=['deterministic', 'stochastic'], default='deterministic',
                    help='Regime whose geometry (grid binarization / reward_k) is used (default deterministic)')
    ap.add_argument('--angled', dest='angled', action='store_true', default=None,
                    help='Enable per-action angled shovel (stochastic only; env self-gates). SET THIS '
                         'when evaluating an angled-trained ckpt (action_space_size x7, e.g. a run '
                         'tagged _angled7): the eval env is then sized to 3-tuple actions so it matches '
                         'the model. Default: inherit enable_angled_shovel from the config.')
    ap.add_argument('--max_pushes', type=int, default=None,
                    help='Override the episode push-horizon for ALL planners (default: inherit from '
                         'the config). The diverse stochastic set is mp5 — pass --max_pushes 5 if the '
                         "config on this machine still reports 3 (a stale submodule), else an mp5 ckpt "
                         'is capped at a 3-push horizon on scenes that need more.')
    ap.add_argument('--out_dir', default=None, help='Output dir (default: pybullet_eval_output/<timestamp>)')
    ap.add_argument('--seed', type=int, default=42, help='Scene RNG seed')
    ap.add_argument('--n_pebbles', type=int, default=50,
                    help='Target pebbles in the 1-rect pile (in-box only; strays are dropped). '
                         'Kept low so a thin rect pile does not over-mound/spill.')
    ap.add_argument('--grid', default=None,
                    help='Skip scene generation and use this occupancy .npy directly (implies --no_sim)')
    ap.add_argument('--scene', default=None,
                    help='Reproduce a SAVED diverse test scene (scene_NNNN.npz from '
                         'pybullet_diverse_data_creator with save_scene=True) in physics and plan '
                         'ONLINE on it, instead of the random 1-rect pile. Restores the exact '
                         'pebble layout that produced the sibling occ_NNNN.npy. Mutually exclusive '
                         'with --grid; keeps physics/GIFs on (unlike --grid).')

    ap.add_argument('--algos', default='all',
                    help="Comma list of neural slots to run (az_det,az_stoch,mz_det,mz_stoch,stmz) or 'all'")
    for slot in NEURAL_SLOTS:
        ap.add_argument(f'--{slot}', default=None, help=f'{slot} ckpt (default: DEFAULT_CKPTS)')
    ap.add_argument('--no_defaults', action='store_true', help='Ignore DEFAULT_CKPTS')
    ap.add_argument('--vanilla', action='store_true', help='Also run vanilla MCTS')
    ap.add_argument('--vanilla_only', action='store_true', help='Run ONLY vanilla MCTS (no torch)')

    ap.add_argument('--num_simulations', type=int, default=200, help='MCTS sims for neural planners')
    ap.add_argument('--vanilla_sims', type=int, default=None, help='Rollouts/step for vanilla (default: num_simulations)')

    ap.add_argument('--no_sim', action='store_true', help='Skip physics execution / GIFs (plots only)')
    ap.add_argument('--gif_fps', type=int, default=20)
    ap.add_argument('--gif_res', type=int, default=400)
    ap.add_argument('--max_gif_frames', type=int, default=1200,
                    help='Global frame budget for the whole plan (raised so multi-push plans '
                         'with slow yaw rotations are captured to completion)')
    ap.add_argument('--max_seg_frames', type=int, default=90,
                    help='Per-segment frame cap so one slow move cannot starve later pushes')
    ap.add_argument('--hold_frames', type=int, default=12,
                    help='Frames held on the final cleared scene so the GIF ends on completion')
    ap.add_argument('--capture_every', type=int, default=15, help='Capture a frame every N sim steps')
    ap.add_argument('--max_velocity', type=float, default=0.5)
    ap.add_argument('--max_force', type=float, default=10000.0)
    ap.add_argument('--tolerance', type=float, default=0.01)
    ap.add_argument('--move_max_steps', type=int, default=5000)
    args = ap.parse_args()

    if args.scene is not None and args.grid is not None:
        sys.exit("pass only one of --grid (plan on a saved occupancy .npy, no sim) / "
                 "--scene (reproduce a saved physics scene and plan online).")

    if args.out_dir:
        out_dir = Path(args.out_dir)
    elif args.scene is not None:
        # Meaningful, stable dir keyed to the scene so re-running --scene overwrites in place
        # instead of littering timestamped dirs (scene_0042.npz -> .../scene_0042/).
        _stem = Path(args.scene).stem
        out_dir = _HERE / 'pybullet_eval_output' / \
            (_stem if _stem.startswith('scene_') else f'scene_{_stem}')
    else:
        out_dir = _HERE / 'pybullet_eval_output' / datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir.mkdir(parents=True, exist_ok=True)

    spec = build_spec(args.eval)
    # CLI wins over the config default: --angled forces the whole eval action space to the 3-tuple
    # (angled) shovel so an angled-trained ckpt's x7 model matches the env it is scored on. Applied
    # to EVERY planner (the shared spec is forced onto each env via _apply_env_spec), so vanilla is
    # searched on the same action set too.
    if args.angled is not None:
        spec['enable_angled_shovel'] = args.angled
    # Pin the push-horizon explicitly when the (possibly stale) config reports the wrong mp: the
    # diverse stochastic set is mp5, so an mp5 ckpt scored at mp3 is starved on multi-push scenes.
    if args.max_pushes is not None:
        spec['max_pushes'] = int(args.max_pushes)
    no_sim = args.no_sim or (args.grid is not None)     # --scene keeps physics/GIFs ON

    print(f"\n{'=' * 70}")
    print("  PYBULLET EVAL + VISUALIZATION")
    print(f"{'=' * 70}")
    print(f"  regime={spec['regime']}  grid_size={spec['grid_size']}  push_width={spec['push_width']}  "
          f"max_pushes={spec['max_pushes']}  reward_k={spec['reward_k']}  stochastic={spec['stochasticity']}")
    print(f"  out_dir: {out_dir}")

    # ── scene + occupancy grid ────────────────────────────────────────────────
    physics_env = controller = robot_id = None
    initial_poses = pebble_ids = pebble_urdf = None
    if args.grid is not None:
        occ_grid = np.load(args.grid)
        gs = spec['grid_size']
        PreprocessEnvironment(
            boundary_points=boundary_points(gs), push_width=spec['push_width'],
            stochasticity=spec['stochasticity'], grid_size=gs,
            binary_grid=not spec['stochasticity'],
        ).draw_grid_environment(occ_grid, save_path=str(out_dir / '04_occupancy_grid.png'))
        print(f"  loaded grid: {args.grid}  shape={occ_grid.shape}")
    elif args.scene is not None:
        print(f"\n  Reproducing saved scene {Path(args.scene).name} …")
        physics_env, controller, initial_poses, pebble_ids, pebble_urdf = \
            setup_scene_from_saved(spec, args, out_dir, args.scene)
        robot_id = physics_env.robot_id
        occ_grid, _ = capture_grid(controller, spec, out_dir)
        # Fidelity readout: how closely the reproduced grid matches the sibling occ_NNNN.npy the
        # scene was saved from (should be near-identical; physics is the ground truth either way).
        _report_scene_fidelity(occ_grid, args.scene, spec)
    else:
        print("\n  Building scene …")
        physics_env, controller, initial_poses, pebble_ids, pebble_urdf = setup_scene(spec, args, out_dir)
        robot_id = physics_env.robot_id
        occ_grid, _ = capture_grid(controller, spec, out_dir)

    grid_npy = out_dir / 'scene_grid.npy'
    np.save(grid_npy, occ_grid.astype(np.uint8) if occ_grid.dtype == bool else occ_grid.astype(np.float32))

    # ── which planners? ───────────────────────────────────────────────────────
    planners = []          # (label, callable() -> (steps, push_env, summary))
    if args.vanilla_only:
        planners.append(('Vanilla', lambda: plan_vanilla(occ_grid, spec, args.vanilla_sims or args.num_simulations)))
    else:
        requested = list(NEURAL_SLOTS) if args.algos == 'all' else \
            [s.strip() for s in args.algos.split(',') if s.strip()]
        print(f"\n  Resolving neural checkpoints ({'defaults ON' if not args.no_defaults else 'defaults OFF'}):")
        for slot in requested:
            if slot not in NEURAL_SLOTS:
                print(f"  [skip {slot}: unknown slot]"); continue
            label, algo = NEURAL_SLOTS[slot]
            try:
                ckpt = resolve_neural_ckpt(slot, getattr(args, slot), not args.no_defaults)
            except Exception as e:
                print(f"  [skip {label}: could not resolve ckpt ({e})]"); continue
            if not ckpt:
                continue
            if algo == 'alphazero':
                planners.append((label, (lambda c=ckpt: plan_alphazero(c, grid_npy, spec, args.num_simulations))))
            else:
                planners.append((label, (lambda c=ckpt: plan_muzero(c, grid_npy, spec, args.num_simulations))))
        if args.vanilla:
            planners.append(('Vanilla', lambda: plan_vanilla(occ_grid, spec, args.vanilla_sims or args.num_simulations)))

    if not planners:
        print("\n  No planners selected. Pass --vanilla / --vanilla_only / --algos with ckpts.")
        _close(physics_env)
        return
    print(f"  Planners: {', '.join(lbl for lbl, _ in planners)}")

    gcfg = dict(max_velocity=args.max_velocity, max_force=args.max_force, tolerance=args.tolerance,
                max_steps=args.move_max_steps, capture_every=max(1, args.capture_every),
                res=args.gif_res, max_frames=args.max_gif_frames,
                max_seg_frames=max(1, args.max_seg_frames), hold_frames=max(0, args.hold_frames))

    # ── run each planner ──────────────────────────────────────────────────────
    results = []
    for label, plan_fn in planners:
        print(f"\n  ── {label} ──")
        t0 = time.perf_counter()
        try:
            steps, push_env, summary = plan_fn()
        except Exception as e:
            print(f"    [plan failed: {type(e).__name__}: {e}]")
            import traceback; traceback.print_exc()
            continue
        plan_t = time.perf_counter() - t0
        print(f"    plan: {len(steps)} pushes  cov={summary['coverage']:.3f}  "
              f"len={summary['path_length']:.2f}  ret={summary['episode_return']:.3f}  "
              f"success={summary['success']:.0f}  ({plan_t:.1f}s)")

        global_path, pushes, normed_path = build_paths_from_steps(push_env, steps)
        # Draw the plan with the SAME renderer the notebook / data creator use — the
        # planner's own push_env has draw_grid_environment (+ shovel_type='flat' for the
        # push rectangles), so path_*.png matches 04_occupancy_grid.png's format.
        # annotate_order numbers each push (1,2,3 …) and colors it by order so the
        # sequence is unambiguous; travel_path overlays the shovel trajectory (home
        # s=0 -> push1 -> push2 …) so the physical start/continuity is legible.
        push_env.draw_grid_environment(occ_grid, pushes=pushes,
                                       annotate_order=True, travel_path=normed_path,
                                       save_path=str(out_dir / f'path_{label}.png'))

        gif_path = None
        if not no_sim and controller is not None:
            pebble_ids = reset_scene(initial_poses, pebble_urdf, pebble_ids, robot_id, controller)
            robot_positions = global_path_to_robot(global_path)
            frames, pebble_ids = execute_and_capture(controller, robot_id, robot_positions, gcfg,
                                                     bounds=WORKSPACE_BOUNDS, pebble_ids=pebble_ids)
            gif_path = out_dir / f'sim_{label}.gif'
            save_gif(frames, gif_path, args.gif_fps)
            print(f"    gif: {gif_path.name}  ({len(frames)} frames)")

        results.append((label, summary, plan_t, gif_path))

    _write_summary(out_dir, spec, results)
    _close(physics_env)
    print(f"\n  Done. Outputs in {out_dir}\n")


def _write_summary(out_dir, spec, results):
    import csv
    lines = [f"regime={spec['regime']} grid_size={spec['grid_size']} reward_k={spec['reward_k']}", ""]
    lines.append(f"{'Planner':<12}{'Success':>9}{'Coverage':>10}{'Pushes':>8}{'Length':>9}{'Return':>9}{'PlanS':>8}")
    for label, s, t, _ in results:
        lines.append(f"{label:<12}{s['success']:>9.0f}{s['coverage']:>10.3f}{s['num_pushes']:>8}"
                     f"{s['path_length']:>9.2f}{s['episode_return']:>9.3f}{t:>8.1f}")
    (out_dir / 'summary.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('\n' + '\n'.join(lines))
    with open(out_dir / 'summary.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['planner', 'success', 'coverage', 'num_pushes', 'path_length', 'episode_return', 'plan_time_s', 'gif'])
        for label, s, t, gif in results:
            w.writerow([label, s['success'], round(s['coverage'], 4), s['num_pushes'],
                        round(s['path_length'], 4), round(s['episode_return'], 4), round(t, 2),
                        gif.name if gif else ''])


def _close(physics_env):
    if physics_env is not None:
        try:
            physics_env.close()
        except Exception:
            pass


if __name__ == '__main__':
    main()
