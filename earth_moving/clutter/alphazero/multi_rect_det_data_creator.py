"""Generate deterministic occupancy grids with 1, 2, or 3 rectangles.

Matches the preprocessing flow in single_rect_det_data_creator.py:
    particles -> density grid -> occupancy grid.

Configure the two lines at the top of main():
    num_rects = 1 | 2 | 3
    split     = 'train' | 'test'

Output directory is derived automatically:
    train / 1 rect  →  data/deterministic/1_rect_occupancy_grids
    test  / 2 rects →  data/deterministic/2_rect_occupancy_grids_test
    etc.
"""

from __future__ import annotations

from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

repo_root = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(repo_root))
from earth_moving.clutter.mcts_vanilla_v1.preprocess_environment_v1 import (
    PreprocessEnvironment,
)


def build_boundary_points(grid_size: int) -> list[tuple[float, float]]:
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, grid_size, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, grid_size, endpoint=False)]
    )


def save_grid_png(grid: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    plt.figure(figsize=(4, 4))
    plt.imshow(grid, origin="lower", cmap="gray")
    plt.axis("off")
    plt.tight_layout(pad=0)
    plt.savefig(path, dpi=120)
    plt.close()


def generate_oriented_rect_particles(
    rng: np.random.Generator,
    num_particles: int,
    center: np.ndarray,
    length: float,
    width: float,
    angle_rad: float,
) -> np.ndarray:
    dir_vector  = np.array([np.cos(angle_rad),  np.sin(angle_rad)])
    perp_vector = np.array([-dir_vector[1],      dir_vector[0]])
    t_vals = rng.uniform(-length / 2.0, length / 2.0, num_particles)
    s_vals = rng.uniform(-width  / 2.0, width  / 2.0, num_particles)
    return center + np.outer(t_vals, dir_vector) + np.outer(s_vals, perp_vector)


def main() -> None:
    # ── CONFIGURE HERE ────────────────────────────────────────────────────────
    num_rects = 1      # 1, 2, or 3 rectangles per grid
    split     = 'test'  # 'train' (no seed → OS entropy) or 'test' (fixed seed)
    num_grids = 100
    grid_size = 10     # 20 = original resolution; 10 → dir gets a _gs10 suffix
    # ─────────────────────────────────────────────────────────────────────────

    # Seeds: training sets use None (OS entropy, matches existing training data
    # generation convention).  Test sets use a fixed integer per num_rects so
    # each test set is reproducible and distinct from its training counterpart.
    _test_seeds = {1: 999, 2: 1001, 3: 1003}
    seed = None if split == 'train' else _test_seeds[num_rects]
    rng  = np.random.default_rng(seed)

    # Per-rect geometry ranges (same as single_rect_det_data_creator.py)
    num_particles_range = (100, 1000)
    length_range        = (0.2, 0.8)
    width_range         = (0.05, 0.1)
    angle_options       = np.linspace(0, np.pi, 9)
    bounding_box        = np.array([[0.0, 0.0], [1.0, 1.0]])

    push_width           = 0.2
    particle_radius_world = 0.005
    stochasticity        = False
    binary_grid          = not stochasticity

    boundary_points = build_boundary_points(grid_size)
    preprocess = PreprocessEnvironment(
        boundary_points=boundary_points,
        push_width=push_width,
        stochasticity=stochasticity,
        grid_size=grid_size,
        binary_grid=binary_grid,
    )

    suffix  = '_test' if split == 'test' else ''
    gs_tag  = f'_gs{grid_size}' if grid_size != 20 else ''  # matches 1_rect_occupancy_grids_gs10
    out_dir = Path(__file__).parent / "data" / "deterministic" / f"{num_rects}_rect_occupancy_grids{suffix}{gs_tag}"
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Generating {num_grids} grids  |  num_rects={num_rects}  |  split={split}  |  seed={seed}")
    print(f"Output: {out_dir}")

    for idx in range(num_grids):
        all_particles: list[np.ndarray] = []

        for _ in range(num_rects):
            n_part = int(rng.integers(num_particles_range[0], num_particles_range[1] + 1))
            length = float(rng.uniform(length_range[0], length_range[1]))
            width  = float(rng.uniform(width_range[0],  width_range[1]))
            angle  = float(rng.choice(angle_options))
            center = rng.uniform(low=bounding_box[0], high=bounding_box[1], size=2)
            pts = generate_oriented_rect_particles(
                rng=rng, num_particles=n_part,
                center=center, length=length, width=width, angle_rad=angle,
            )
            all_particles.append(pts)

        particles = np.concatenate(all_particles, axis=0)

        density_grid = preprocess.particles_to_binary_img(
            particles,
            binary_grid_size=1000,
            bounding_box=bounding_box,
            particle_radius_world=particle_radius_world,
        )
        occ_grid, _ = preprocess.binary_img_to_grid(density_grid)

        np.save(out_dir / f"occ_{idx:04d}.npy", occ_grid.astype(np.uint8))
        save_grid_png(density_grid,   out_dir / "vis" / f"img_{idx:04d}.png")
        preprocess.draw_grid_environment(occ_grid, save_path=out_dir / "vis" / f"occ_{idx:04d}.png")

    print(f"Done. Saved {num_grids} grids to {out_dir}")

    # ── duplicate check against the corresponding training set ────────────────
    train_dir = Path(__file__).parent / "data" / "deterministic" / f"{num_rects}_rect_occupancy_grids{gs_tag}"
    if out_dir != train_dir and train_dir.exists():
        train_hashes = {hash(np.load(p).tobytes()) for p in train_dir.glob("*.npy")}
        new_files    = sorted(out_dir.glob("*.npy"))
        duplicates   = [p.name for p in new_files if hash(np.load(p).tobytes()) in train_hashes]
        if duplicates:
            print(f"WARNING: {len(duplicates)} exact duplicate(s) found in training set: {duplicates}")
        else:
            print(f"OK: all {len(new_files)} new grids are distinct from the {len(train_hashes)} training grids.")


if __name__ == "__main__":
    main()
