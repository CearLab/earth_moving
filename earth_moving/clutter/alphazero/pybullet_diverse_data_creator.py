#!/usr/bin/env python3
"""Generate a DIVERSE set of occupancy grids from the PyBullet physics sim.

Sibling of ``multi_rect_det_data_creator.py`` (which builds grids analytically from
sampled particles). This one instead drops real pebble bodies into the PyBullet
workspace, lets them settle, takes the top-down camera shot, and runs the SAME
image -> binary mask -> occupancy grid pipeline the pybullet evaluator uses
(``pybullet_eval_visualizer.capture_grid``). The result is "real" generalized data:
grids that come out of physics, not from a clean particle sampler, so a model
trained on the analytic 1/2/3-rect sets can be tested on out-of-distribution
layouts.

Diversity — every grid is one of these scene types (mix + counts set in ``MIX``):
    1rect / 2rect / 3rect : thin oriented rectangular piles (like the training sets)
    blobs                 : a few isotropic Gaussian clusters
    uniform               : an even scatter over the workspace (sparse -> medium)
    mixed                 : 1-2 rects together with 1-2 blobs

Physics fidelity notes:
    * Pebbles are size-DIVERSIFIED: 1.0-2.0 cm cubes (mass 1-2 g), mixed within each
      scene, written as URDF variants under the output dir's urdf/.
    * Every scene is capped to a SINGLE thin pebble layer (``thin_single_layer``),
      mirroring the layer cap in ``pybullet_eval_visualizer.generate_1rect_positions``
      so piles don't mound up / roll and blow the footprint past ~1 cell.
    * Footprint fidelity: pebbles are PLACED at their resting height (near-zero drop)
      with high lateral friction + zero restitution, so they barely move on settling —
      the settled footprint equals the sampled shape instead of bouncing/rolling wider.
    * Pebbles that settle outside the workspace are parked out of frame before the
      shot (same as ``remove_out_of_bounds_pebbles`` at train time).
    * A fixed pool of pebble bodies is loaded ONCE and repositioned per scene (no
      loadURDF / removeBody churn), so generating ~100 grids stays fast.

The occupancy-grid extraction (camera -> crop -> threshold -> grid) is identical to
the evaluator's, so these grids match exactly what the planners see at eval time —
only the pebble LAYOUTS are new.

Set ``stochastic = True`` in main() to emit FRACTIONAL density grids (per-cell fill in
[0,1], saved float32) matching the stochastic-push eval, instead of binary 0/1 grids.

Output (mirrors the multi_rect creator's layout):
    data/pybullet_generalized/diverse_occupancy_grids_gs10[_stochastic][_<split>]/
        occ_0000.npy ...            (grid_size, grid_size) grids — uint8 (binary) or float32 (stochastic)
        scene_0000.npz ...          settled pebble bodies for that grid (positions xyz, sizes, yaws;
                                    save_scene=True) — lets pybullet_eval_visualizer reproduce the
                                    EXACT physical layout and plan on it online
        vis/topview_0000.png ...    top-down camera shot per scene (oriented to the grid frame)
        vis/occ_0000.png ...        draw_grid_environment render per scene
        montage.png                 contact sheet of every occupancy grid (eyeball the diversity)
        montage_topview.png         contact sheet of the top-down crops (same frame as montage.png)
        manifest.csv                idx, type, k, n_pebbles, occupied_cells

All displays (both montages + the per-scene PNGs) are drawn in the SAME frame the
occupancy grid uses (draw_grid_environment's), so the top-view and the grid line up
cell-for-cell instead of appearing mirrored. The saved occ_*.npy is the raw eval-pipeline
grid, untouched — only the visualisations are re-oriented.

Run on the PyBullet machine (needs pybullet + the shovel/pebble URDFs):
    python pybullet_diverse_data_creator.py
Edit the CONFIGURE-HERE block in main() to change the mix / count / seed / split.
    * TEST set (default): TARGET_TOTAL=None, split='test'  -> 100 reproducible grids.
    * TRAINING set: split='train', TARGET_TOTAL=600-1000 (same category proportions),
      save_vis=False to skip the hundreds of per-scene PNGs.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use('Agg')                       # headless: never open a window
import matplotlib.pyplot as plt
import cv2

# ── path setup (find the mcts / shovel modules regardless of cwd) ───────────────
_HERE     = Path(__file__).resolve().parent                 # clutter/alphazero/
_PKG_ROOT = _HERE.parents[1]                                 # earth_moving/
_MCTS     = _PKG_ROOT / 'clutter' / 'mcts_vanilla_v1'
_SHOVEL   = _PKG_ROOT / 'clutter' / 'shovel'
for _p in (str(_MCTS), str(_SHOVEL)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from preprocess_environment_v1 import PreprocessEnvironment   # noqa: E402

import pybullet as p                                          # noqa: E402
import pybullet_data                                          # noqa: E402


# ── constants (mirror pybullet_eval_visualizer.py so grids match eval) ──────────
WORKSPACE_BOUNDS = {'x_min': 0.1, 'x_max': 0.6, 'y_min': -0.25, 'y_max': 0.25}
CAM_TARGET   = [0.35, 0.0, 0.0]
CAM_DISTANCE = 0.866
CAM_PIXELS   = 1000
SQUARE_SIZE  = 500
BB_SIZE      = 0.5                 # normalized [0,1] grid frame -> physical metres

# Pebbles are size-diversified: each pool body is one of these cube sizes (metres),
# with mass scaling 1 g -> 2 g linearly over 1.0 cm -> 2.0 cm. A scene therefore
# contains a MIX of sizes (bodies 0..n-1 of the pool are used per scene).
PEBBLE_SIZES_M = np.linspace(0.010, 0.020, 6)   # 1.0, 1.2, 1.4, 1.6, 1.8, 2.0 cm
PEBBLE_SIZE_MAX = float(PEBBLE_SIZES_M.max())    # 0.02 m — used to space the single layer

MARGIN       = 0.03                # keep pebbles this far (normalized) off the box edge
MIN_BLOB_SEP = 0.36                # min normalized distance between blob centers (keeps blobs separate)
LAYER_SPACING = 1.25               # min pebble spacing = LAYER_SPACING * PEBBLE_SIZE_MAX (single layer)
MAX_PEBBLES  = 500                 # pool size / per-scene cap (perf + single-layer safety)
MIN_PEBBLES  = 5                   # regenerate a scene if fewer survive (also the sparse-scene floor)
# Near-zero drop + high friction / zero restitution keeps the settled footprint equal
# to the PLACED shape (no bounce/roll spreading a thin rect past its sampled width).
DROP_GAP     = 0.002               # metres above rest (rest z = side/2) each pebble is placed
SETTLE_STEPS = 100
PARK_XY      = 30.0                # park unused/escaped pebbles here, far out of camera frame


# ════════════════════════════════════════════════════════════════════════════
# Scene layout generators — all return normalized points in [0,1]^2 (pre-thinning)
# ════════════════════════════════════════════════════════════════════════════

def build_boundary_points(grid_size: int):
    """Same [0,1]^2 boundary loop the data creators / eval use — draw_grid_environment
    needs it to draw the box outline."""
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
    )


def _keep_inside(pts: np.ndarray, margin: float = MARGIN) -> np.ndarray:
    """Drop points outside [margin, 1-margin]^2 (like the data creators: out-of-box
    particles simply don't register, rather than being clipped onto the edge)."""
    if len(pts) == 0:
        return pts
    inside = np.all((pts >= margin) & (pts <= 1.0 - margin), axis=1)
    return pts[inside]


def thin_single_layer(pts: np.ndarray, rng: np.random.Generator,
                      spacing: float = LAYER_SPACING) -> np.ndarray:
    """Cap the cloud to a single thin layer: bin points to a fine grid sized to the
    pebble footprint and keep one (random) representative per occupied bin. This is
    the generic version of the area-based layer cap in
    ``pybullet_eval_visualizer.generate_1rect_positions`` — it keeps settled piles
    ~1 cell thick for rects, blobs and uniform scatter alike."""
    if len(pts) == 0:
        return pts
    cell = (spacing * PEBBLE_SIZE_MAX) / BB_SIZE        # bin width in normalized units
    fine = max(1, int(round(1.0 / cell)))
    order = rng.permutation(len(pts))                   # random representative per bin
    pts = pts[order]
    bins = np.clip(np.floor(pts * fine).astype(int), 0, fine - 1)
    keys = bins[:, 0] * fine + bins[:, 1]
    _, keep = np.unique(keys, return_index=True)
    return pts[np.sort(keep)]


def _finalize(pts: np.ndarray, rng: np.random.Generator, frac: float) -> np.ndarray:
    """keep-inside -> single-layer thin -> subsample to a density fraction -> cap."""
    pts = thin_single_layer(_keep_inside(pts), rng)
    if 0.0 < frac < 1.0 and len(pts) > 0:
        k = max(MIN_PEBBLES, int(round(len(pts) * frac)))
        if k < len(pts):
            pts = pts[rng.choice(len(pts), size=k, replace=False)]
    if len(pts) > MAX_PEBBLES:
        pts = pts[rng.choice(len(pts), size=MAX_PEBBLES, replace=False)]
    return pts


def gen_rects(rng, num_rects, pool_per=1400):
    """``num_rects`` thin oriented rectangles. Ranges are in NORMALIZED [0,1] box units
    (fraction of the 0.5 m workspace), tightened so the settled pile stays ~1 cell wide:
        length 0.3-0.7 -> 15-35 cm ;  width 0.04-0.08 -> 2-4 cm (~0.4-0.8 cell)
    angle in linspace(0,pi,9), matching the analytic rect datasets."""
    length_range, width_range = (0.3, 0.7), (0.04, 0.08)
    angle_options = np.linspace(0.0, np.pi, 9)
    out = []
    for _ in range(num_rects):
        length = float(rng.uniform(*length_range))
        width  = float(rng.uniform(*width_range))
        angle  = float(rng.choice(angle_options))
        center = rng.uniform(0.15, 0.85, size=2)
        d    = np.array([np.cos(angle), np.sin(angle)])
        perp = np.array([-d[1], d[0]])
        t = rng.uniform(-length / 2.0, length / 2.0, pool_per)
        s = rng.uniform(-width / 2.0,  width / 2.0,  pool_per)
        out.append(center + np.outer(t, d) + np.outer(s, perp))
    return np.concatenate(out, axis=0)


def _sample_separated_centers(rng, k, lo=0.15, hi=0.85,
                              min_sep=MIN_BLOB_SEP, tries=60):
    """Sample ``k`` centers in [lo,hi]^2 that are >= ``min_sep`` apart (rejection
    sampling). Keeps blobs from landing on top of each other and merging into one
    clump; if separation can't be met in ``tries`` draws it keeps the most-separated
    candidate so far, so it never fails."""
    centers = []
    for _ in range(k):
        best, best_d = None, -1.0
        for _t in range(tries):
            c = rng.uniform(lo, hi, size=2)
            d = min((float(np.linalg.norm(c - pc)) for pc in centers), default=np.inf)
            if d >= min_sep:
                best = c
                break
            if d > best_d:
                best, best_d = c, d
        centers.append(best)
    return centers


def gen_blobs(rng, num_blobs, pool_per=1000):
    """``num_blobs`` isotropic-ish Gaussian clusters (mildly anisotropic + rotated).
    Centers are forced >= MIN_BLOB_SEP apart so multiple blobs read as SEPARATE clumps
    instead of overlapping into a single mass. std 0.02-0.05 normalized (1-2.5 cm) keeps
    each a tight clump — small enough that even centers ~MIN_BLOB_SEP apart don't touch."""
    out = []
    for center in _sample_separated_centers(rng, num_blobs):
        sx, sy = rng.uniform(0.02, 0.05), rng.uniform(0.02, 0.05)
        ang = rng.uniform(0.0, np.pi)
        R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        pts = (rng.normal(0.0, 1.0, size=(pool_per, 2)) * np.array([sx, sy])) @ R.T + center
        out.append(pts)
    return np.concatenate(out, axis=0)


def gen_uniform(rng, n_target):
    """Even scatter of ``n_target`` isolated pebbles: half the time over the whole box,
    half over a random sub-rectangle. Because ONE pebble already fills its grid cell
    (occupancy threshold is density>0.01 ~= 1 pebble), the pebble COUNT — not a
    fine-layer cap — is what sets how full the grid comes out, so this spans sparse
    scatter -> near-full depending on ``n_target``."""
    if rng.random() < 0.5:
        lo, hi = np.full(2, MARGIN), np.full(2, 1.0 - MARGIN)
    else:
        lo = rng.uniform(0.05, 0.30, size=2)
        hi = rng.uniform(0.70, 0.95, size=2)
    return rng.uniform(lo, hi, size=(int(n_target), 2))


def generate_scene_norm(category: str, rng: np.random.Generator):
    """Return (normalized_points Nx2, meta_dict) for one scene of the given category.
    ``meta['k']`` records the shape count (# rects / # blobs) for the manifest."""
    # frac subsamples the single-layer cap, so it doubles as the per-shape pebble-count
    # knob (fewer pebbles, in a range) — the shape still reads because 1 pebble ~= 1 cell.
    # Ranges are WIDE (down to the MIN_PEBBLES floor, up to full) for count diversity:
    # some scenes are sparse/skeletal, some densely filled.
    if category in ('1rect', '2rect', '3rect'):
        k = int(category[0])
        pts = _finalize(gen_rects(rng, k), rng, frac=float(rng.uniform(0.35, 1.0)))
        return pts, {'k': k}
    if category == 'blobs':
        k = int(rng.integers(1, 4))                    # 1..3 blobs
        pts = _finalize(gen_blobs(rng, k), rng, frac=float(rng.uniform(0.4, 1.0)))
        return pts, {'k': k}
    if category == 'uniform':
        # Count range -> sparse scatter .. medium. thin only removes physical overlaps;
        # no frac subsample (the count itself sets the density). Capped well below "full"
        # so uniform stays visibly a SCATTER, not a solid block.
        n_target = int(rng.integers(6, 95))
        pts = thin_single_layer(_keep_inside(gen_uniform(rng, n_target)), rng)
        if len(pts) > MAX_PEBBLES:
            pts = pts[rng.choice(len(pts), size=MAX_PEBBLES, replace=False)]
        return pts, {'k': 0}
    if category == 'mixed':
        n_rect = int(rng.integers(1, 3))               # 1..2 rects
        n_blob = int(rng.integers(1, 3))               # 1..2 blobs
        pool = np.concatenate([gen_rects(rng, n_rect), gen_blobs(rng, n_blob)], axis=0)
        pts = _finalize(pool, rng, frac=float(rng.uniform(0.4, 1.0)))
        return pts, {'k': n_rect + n_blob}
    raise ValueError(f"unknown scene category: {category}")


def norm_to_world(norm_pts: np.ndarray, bounds=WORKSPACE_BOUNDS) -> np.ndarray:
    """Map normalized [0,1]^2 -> physical workspace (x, y), same convention as the
    evaluator's ``generate_1rect_positions``."""
    xw = bounds['x_min'] + norm_pts[:, 0] * (bounds['x_max'] - bounds['x_min'])
    yw = bounds['y_min'] + norm_pts[:, 1] * (bounds['y_max'] - bounds['y_min'])
    return np.stack([xw, yw], axis=1)


# ════════════════════════════════════════════════════════════════════════════
# PyBullet: pooled pebble bodies + top-view capture (no shovel/robot in frame)
# ════════════════════════════════════════════════════════════════════════════

def _pebble_mass(side_m: float) -> float:
    """Mass in kg, linear 1 g -> 2 g over side 1.0 cm -> 2.0 cm (as requested)."""
    lo, hi = PEBBLE_SIZES_M.min(), PEBBLE_SIZES_M.max()
    frac = 0.0 if hi == lo else (side_m - lo) / (hi - lo)
    return 1e-3 + frac * (2e-3 - 1e-3)


def write_pebble_variant(side_m: float, out_dir: Path) -> str:
    """Write a cube-pebble URDF of the given side (m) with matching mass + solid-cube
    inertia (m*s^2/6). Kept the same dark colour (rgba 0.15) as the stock pebble so the
    grayscale threshold (<40) still detects it. Returns the file path."""
    mass = _pebble_mass(side_m)
    inertia = mass * side_m ** 2 / 6.0
    s = f"{side_m:g}"
    urdf = f'''<?xml version="1.0"?>
<robot name="pebble">
  <material name="black"><color rgba="0.15 0.15 0.15 1.0"/></material>
  <link name="pebbles_link">
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><box size="{s} {s} {s}"/></geometry><material name="black"/></visual>
    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><box size="{s} {s} {s}"/></geometry></collision>
    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{mass:g}"/>
      <inertia ixx="{inertia:g}" ixy="0" ixz="0" iyy="{inertia:g}" iyz="0" izz="{inertia:g}"/></inertial>
  </link>
</robot>'''
    path = out_dir / f"pebble_{int(round(side_m * 1000))}mm.urdf"
    path.write_text(urdf, encoding='utf-8')
    return str(path)


def connect_and_load_pool(out_dir: Path, rng: np.random.Generator):
    """Connect headless, load a high-friction ground plane, and pre-load MAX_PEBBLES pebble
    bodies of MIXED sizes (parked out of frame). High lateral friction + zero restitution
    per body stops the bounce/roll that used to smear a thin rect past its sampled width.
    Returns (pool_ids, park_positions, pool_sides)."""
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    plane = p.loadURDF("plane.urdf")
    p.changeDynamics(plane, -1, lateralFriction=1.0, restitution=0.0)

    variant_paths = {float(s): write_pebble_variant(float(s), out_dir) for s in PEBBLE_SIZES_M}
    pool_sides = rng.choice(PEBBLE_SIZES_M, size=MAX_PEBBLES)     # i.i.d. mix over the pool

    park_pos, pool = [], []
    for j in range(MAX_PEBBLES):
        pos = [PARK_XY + (j % 25) * 0.1, PARK_XY + (j // 25) * 0.1, 0.05]
        park_pos.append(pos)
        pid = p.loadURDF(variant_paths[float(pool_sides[j])], pos, [0, 0, 0, 1])
        p.changeDynamics(pid, -1, lateralFriction=1.0, spinningFriction=0.01,
                         rollingFriction=0.01, restitution=0.0,
                         linearDamping=0.05, angularDamping=0.05)
        pool.append(pid)
    for _ in range(20):
        p.stepSimulation()
    return pool, park_pos, pool_sides


def _park(pid, pos):
    p.resetBasePositionAndOrientation(pid, pos, [0, 0, 0, 1])
    p.resetBaseVelocity(pid, [0, 0, 0], [0, 0, 0])


def place_scene(pool, park_pos, pool_sides, world_xy, rng):
    """Reposition the pool for one scene: place the first N pebbles at ``world_xy`` at rest
    height (flat cube, random yaw, near-zero drop so it barely moves), park the rest,
    settle, then park any that ended up outside the workspace so the grid reflects
    in-bounds pebbles only (mirrors remove_out_of_bounds_pebbles)."""
    n = len(world_xy)
    for i, (x, y) in enumerate(world_xy):
        z = float(pool_sides[i]) / 2.0 + DROP_GAP                 # just above resting height
        quat = p.getQuaternionFromEuler([0, 0, float(rng.uniform(0, 2 * np.pi))])
        p.resetBasePositionAndOrientation(pool[i], [float(x), float(y), z], quat)
        p.resetBaseVelocity(pool[i], [0, 0, 0], [0, 0, 0])
    for j in range(n, len(pool)):
        _park(pool[j], park_pos[j])

    for _ in range(SETTLE_STEPS):
        p.stepSimulation()

    b = WORKSPACE_BOUNDS
    for i in range(n):
        (x, y, _z), _ = p.getBasePositionAndOrientation(pool[i])
        if not (b['x_min'] <= x <= b['x_max'] and b['y_min'] <= y <= b['y_max']):
            _park(pool[i], park_pos[i])
    for _ in range(5):
        p.stepSimulation()


def capture_top_view() -> np.ndarray:
    """Top-down grayscale shot, identical to ShovelController.get_top_view (fov 60,
    yaw 0, pitch -90). Returns (CAM_PIXELS, CAM_PIXELS, 1) uint8."""
    view = p.computeViewMatrixFromYawPitchRoll(CAM_TARGET, CAM_DISTANCE, 0, -90.0, 0, 2)
    proj = p.computeProjectionMatrixFOV(60, 1, 0.1, 20)
    img = p.getCameraImage(CAM_PIXELS, CAM_PIXELS, viewMatrix=view, projectionMatrix=proj,
                           shadow=1, lightDirection=[1, 1, 1])
    im = np.reshape(np.array(img[2], dtype=np.uint8), (img[1], img[0], 4))[:, :, :3]
    im = cv2.cvtColor(im, cv2.COLOR_RGB2GRAY)
    return np.expand_dims(im, 2)


# ════════════════════════════════════════════════════════════════════════════
# Output helpers
# ════════════════════════════════════════════════════════════════════════════

def _crop_to_grid_frame(crop: np.ndarray) -> np.ndarray:
    """Re-orient a raw top-down camera crop into the SAME frame as the occupancy grid.
    The eval pipeline builds the grid via grid[gx,gy] <- crop[S-1-gy, gx] (a vertical
    flip inside transform_pybullet_image_to_grid, then the transposed write in
    binary_img_to_grid). Applying np.flipud here and displaying with origin='lower'
    makes a pebble land at the exact same spot in the top-view as in the grid montage /
    draw_grid_environment render — so the two montages line up instead of looking mirrored."""
    return np.flipud(crop)


def save_topview_png(top_gray_crop: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    plt.figure(figsize=(4, 4))
    plt.imshow(_crop_to_grid_frame(top_gray_crop), cmap='gray', origin='lower')
    plt.axis('off')
    plt.tight_layout(pad=0)
    plt.savefig(path, dpi=120)
    plt.close()


def save_montage(records, out_dir: Path, cols: int = 10) -> None:
    """Contact sheet of every occupancy grid — the fastest way to eyeball the diversity."""
    n = len(records)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(cols * 1.4, rows * 1.55))
    axes = np.atleast_1d(axes).ravel()
    for ax, (idx, typ, grid) in zip(axes, records):
        # grid.T + origin='lower' == the canonical draw_grid_environment frame.
        ax.imshow(grid.T, origin='lower', cmap='gray_r', vmin=0, vmax=1)
        ax.set_title(f"{idx:03d} {typ}", fontsize=5)
        ax.axis('off')
    for ax in axes[n:]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(out_dir / 'montage.png', dpi=150)
    plt.close(fig)


def save_topview_montage(top_records, out_dir: Path, cols: int = 10) -> None:
    """Contact sheet of the top-down camera crops the grids were extracted from — shows
    the actual settled pebble layouts (dark on light). Re-oriented into the grid frame
    so each scene sits in the SAME place/orientation as in montage.png (no mirror)."""
    n = len(top_records)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(cols * 1.4, rows * 1.55))
    axes = np.atleast_1d(axes).ravel()
    for ax, (idx, typ, crop) in zip(axes, top_records):
        ax.imshow(_crop_to_grid_frame(crop), cmap='gray', origin='lower')
        ax.set_title(f"{idx:03d} {typ}", fontsize=5)
        ax.axis('off')
    for ax in axes[n:]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(out_dir / 'montage_topview.png', dpi=150)
    plt.close(fig)


def scale_mix(mix: dict, target_total: int) -> dict:
    """Scale the category counts in ``mix`` to sum to exactly ``target_total`` while
    preserving proportions (largest-remainder / Hamilton rounding). Used to spin up a
    big TRAINING set with the SAME per-category shares as the 100-grid test set —
    just set TARGET_TOTAL in main()."""
    weights = {k: float(v) for k, v in mix.items() if v > 0}
    W = sum(weights.values())
    raw = {k: target_total * w / W for k, w in weights.items()}
    counts = {k: int(math.floor(x)) for k, x in raw.items()}
    leftover = target_total - sum(counts.values())
    for k in sorted(weights, key=lambda k: raw[k] - counts[k], reverse=True)[:leftover]:
        counts[k] += 1
    return counts


def _subsample_for_montage(records, cap: int = 120):
    """Evenly-spaced subsample so montages of a large (training-sized) run stay legible."""
    if len(records) <= cap:
        return records
    idx = np.linspace(0, len(records) - 1, cap).round().astype(int)
    return [records[i] for i in idx]


# ════════════════════════════════════════════════════════════════════════════
# Main
# ════════════════════════════════════════════════════════════════════════════

def main() -> None:
    # ── CONFIGURE HERE ─────────────────────────────────────────────────────────
    # Scene mix: category -> weight. With TARGET_TOTAL=None these ARE the grid counts
    # (sum=100, the test set); with TARGET_TOTAL set they're proportions scaled to it.
    MIX = {
        '1rect':   18,    # core task orientation; +2 vs prior balance
        '2rect':   18,
        '3rect':   18,
        'blobs':   20,    # 1-3 compact, well-separated clusters (highest internal variance)
        'uniform':  8,    # even scatter, sparse -> medium; DE-emphasized (least like the deploy task)
        'mixed':   18,    # 1-2 rects + 1-2 blobs (rect x blob combinatorics)
    }
    # ── TEST set (default): TARGET_TOTAL=None, split='test' -> 100 reproducible grids.
    # ── TRAINING set: set split='train' and TARGET_TOTAL to e.g. 600-1000; the same
    #    per-category proportions above are preserved (scale_mix). Turn save_vis OFF for
    #    big runs (hundreds of per-scene PNGs); the montages auto-subsample.
    TARGET_TOTAL = None        # None -> use MIX counts as-is (100); else scale MIX to this
    split       = 'test'     # 'test' -> fixed seed (reproducible); 'train' -> OS entropy
    seed        = 20260812    # used when split == 'test'
    grid_size   = 10
    stochastic  = True       # False -> binary 0/1 grids; True -> fractional density grids
                              #  (matches the stochastic-push eval; saved as float32, dir gets _stochastic)
    shuffle     = True        # interleave categories so ordering isn't blocky
    save_vis    = False       # per-scene topview + occ PNGs under vis/ (turn OFF for big train runs)
    save_scene  = True        # ALSO save each scene's settled pebble bodies (world xyz + side + yaw)
                              #  as scene_NNNN.npz next to occ_NNNN.npy, so pybullet_eval_visualizer
                              #  can reload this EXACT physical layout and plan on it online. Turn on
                              #  for the reproducible TEST split; the extra files are tiny.
    out_override = None       # set a Path to override the auto output dir
    # ───────────────────────────────────────────────────────────────────────────

    rng = np.random.default_rng(seed if split == 'test' else None)

    mix_counts = MIX if TARGET_TOTAL is None else scale_mix(MIX, int(TARGET_TOTAL))

    # Build the flat list of scene categories, optionally shuffled.
    categories = []
    for cat, cnt in mix_counts.items():
        categories += [cat] * int(cnt)
    if shuffle:
        rng.shuffle(categories)
    total = len(categories)

    suffix = '' if split == 'train' else f'_{split}'
    stoch_tag = '_stochastic' if stochastic else ''
    out_dir = (Path(out_override) if out_override else
               _HERE / 'data' / 'pybullet_generalized' /
               f'diverse_occupancy_grids_gs{grid_size}{stoch_tag}{suffix}')
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"{'=' * 68}")
    print("  PYBULLET DIVERSE DATA CREATOR")
    print(f"{'=' * 68}")
    print(f"  total={total}  split={split}  seed={seed if split == 'test' else 'OS'}  "
          f"grid_size={grid_size}  grid={'stochastic (density)' if stochastic else 'binary'}")
    print(f"  mix: " + '  '.join(f'{k}={v}' for k, v in mix_counts.items()))
    print(f"  out: {out_dir}\n")

    preprocess = PreprocessEnvironment(
        boundary_points=build_boundary_points(grid_size), push_width=0.2,
        stochasticity=stochastic, grid_size=grid_size, binary_grid=not stochastic,
    )

    urdf_dir = out_dir / 'urdf'
    urdf_dir.mkdir(parents=True, exist_ok=True)
    pool, park_pos, pool_sides = connect_and_load_pool(urdf_dir, rng)
    print(f"  pebbles: sizes {', '.join(f'{s * 100:.1f}' for s in PEBBLE_SIZES_M)} cm "
          f"(mass 1-2 g), mixed per scene\n")

    manifest = []
    records = []                                     # (idx, type, grid)  -> occupancy montage
    top_records = []                                 # (idx, type, crop)  -> top-view montage
    try:
        for idx, cat in enumerate(categories):
            # Regenerate if a scene came out too sparse (empty/near-empty grid).
            for _try in range(6):
                norm_pts, meta = generate_scene_norm(cat, rng)
                if len(norm_pts) >= MIN_PEBBLES:
                    break

            world_xy = norm_to_world(norm_pts)
            place_scene(pool, park_pos, pool_sides, world_xy, rng)

            top = capture_top_view()                 # (CAM_PIXELS, CAM_PIXELS, 1)
            occ_grid, total_occupied = preprocess.transform_pybullet_image_to_grid(
                top, rect_size=(CAM_PIXELS, CAM_PIXELS), square_size=SQUARE_SIZE, debug=False)
            # Stochastic grids are FRACTIONAL density in [0,1] -> keep float (uint8 would
            # truncate every partial cell to 0). Binary grids are bool 0/1 -> store uint8.
            occ_float = np.asarray(occ_grid, dtype=float)
            occ_save = occ_float.astype(np.float32) if stochastic else occ_float.astype(np.uint8)
            occupied_cells = int(np.count_nonzero(occ_float > 0.01))

            np.save(out_dir / f"occ_{idx:04d}.npy", occ_save)

            # Persist the settled physical scene (world xyz + side + yaw of each in-bounds
            # pebble) so pybullet_eval_visualizer can reload this EXACT layout and plan on it
            # online. Poses are read AFTER settling + out-of-bounds parking, so they are the
            # very bodies the camera shot into occ_NNNN.npy; only the in-bounds pebbles are
            # saved (parked escapees are off-frame and don't register in the grid). place_scene
            # uses pool[i] with size pool_sides[i] for i in range(n), so index alignment holds.
            if save_scene:
                b = WORKSPACE_BOUNDS
                s_xyz, s_side, s_yaw = [], [], []
                for i in range(len(world_xy)):
                    (px, py, pz), quat = p.getBasePositionAndOrientation(pool[i])
                    if b['x_min'] <= px <= b['x_max'] and b['y_min'] <= py <= b['y_max']:
                        s_xyz.append([px, py, pz])
                        s_side.append(float(pool_sides[i]))
                        s_yaw.append(float(p.getEulerFromQuaternion(quat)[2]))
                np.savez(out_dir / f"scene_{idx:04d}.npz",
                         positions=np.asarray(s_xyz, dtype=float),
                         sizes=np.asarray(s_side, dtype=float),
                         yaws=np.asarray(s_yaw, dtype=float),
                         grid_size=grid_size, stochastic=stochastic, category=cat)

            c = SQUARE_SIZE // 2
            s0, s1 = CAM_PIXELS // 2 - c, CAM_PIXELS // 2 + c
            crop = top[s0:s1, s0:s1, 0]
            top_records.append((idx, cat, crop))
            if save_vis:
                save_topview_png(crop, out_dir / 'vis' / f"topview_{idx:04d}.png")
                preprocess.draw_grid_environment(occ_grid, save_path=str(out_dir / 'vis' / f"occ_{idx:04d}.png"))

            manifest.append(dict(idx=idx, type=cat, k=meta['k'],
                                 n_pebbles=len(world_xy), occupied_cells=occupied_cells))
            records.append((idx, cat, occ_float))
            print(f"  [{idx + 1:3d}/{total}] {cat:<8} k={meta['k']} "
                  f"pebbles={len(world_xy):3d}  occupied={occupied_cells:2d}/{grid_size * grid_size}")
    finally:
        p.disconnect()

    # manifest.csv
    with open(out_dir / 'manifest.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['idx', 'type', 'k', 'n_pebbles', 'occupied_cells'])
        w.writeheader()
        w.writerows(manifest)

    save_montage(_subsample_for_montage(records), out_dir)
    save_topview_montage(_subsample_for_montage(top_records), out_dir)

    # quick diversity summary
    occs = np.array([m['occupied_cells'] for m in manifest])
    print(f"\n  Done. Saved {total} grids to {out_dir}")
    print(f"  occupied cells / grid: min={occs.min()} mean={occs.mean():.1f} max={occs.max()} "
          f"(of {grid_size * grid_size})")
    print(f"  manifest.csv + montage.png + montage_topview.png written.")
    if save_scene:
        print(f"  scene_*.npz written ({total}) — pybullet_eval_visualizer --scene <scene_NNNN.npz> "
              f"reproduces each layout for online planning.")


if __name__ == '__main__':
    main()
