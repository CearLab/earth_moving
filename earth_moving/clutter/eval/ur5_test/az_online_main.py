#!/usr/bin/env python3
"""
Online AlphaZero evaluation on the real UR5 arm.

Loop:  photo -> grid -> AlphaZero plans ONE push -> robot_path csv -> run it on the robot ->
       new photo -> ...   until coverage >= threshold or max_pushes.

The robot csv has the same format and frame as Mcts_offline_main.py. Every csv starts at the pose
where the previous push ended (the first one starts at s=0 with yaw 0). With --lift_z the arm moves
between pushes at that height, and every csv starts and ends lifted.

Usage (from any folder; --ckpt and --matrix have defaults):
    python az_online_main.py --images_dir <folder of the camera photos> --name pile_01

    # Dry run without a robot: one photo, the next grids come from the simulator
    python az_online_main.py --image photo.jpg --name dry --simulate

    # Continue an episode that was stopped (the last planned push counts as executed)
    python az_online_main.py ...same args... --name pile_01 --resume

Every stage is plotted (close the window to continue; --no_show = only save) and saved:

    results/real_robot_results.csv      one row per episode
    results/<name>/
        run_info.json, calibration/     arguments, model config, matrix that was used
        log.txt, session.json           console output, full state (for --resume)
        robot_path.csv                  path of the LATEST push
        pushes.csv                      one row per push: predicted / real coverage, length...
        result.json, episode.png        final metrics, all the steps in one figure
        step_XX/                        XX = pushes done before this photo
            raw.*, warped.png, topdown.png, mask.png
            grid_real.npy / .csv        grid from the photo (grid_sim.* in --simulate)
            observe.png                 all image stages
            compare.png                 predicted grid of the previous push next to the grid of this photo
            push.json, robot_path.csv   the planned push and its path
            grid_pred.npy               simulator prediction (one env.step)
            plan.png                    push on the grid, predicted grid, path on the photo
"""

import argparse
import csv
import json
import shutil
import sys
import time
from copy import deepcopy
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np
import torch
from easydict import EasyDict

HERE = Path(__file__).resolve().parent          # clutter/eval/ur5_test
LZ_ROOT = HERE.parents[2] / 'algorithms' / 'LightZero'
sys.path.insert(0, str(LZ_ROOT / 'zoo' / 'earth_moving' / 'push_planning_v1' / 'eval'))

# Also adds the LightZero / clutter folders to sys.path
from eval_az_stoch import PushLightZeroEnv, find_saved_config, load_alphazero_policy, _build_boundary_points
from preprocess_environment_v1 import PreprocessEnvironment
from push_environment_v1_upd import SHOVEL_GEOM

# Angled shovel, fine-tuned from the flat model
DEFAULT_CKPT = (LZ_ROOT / 'data_az' /
                ('push_planning_v1_alphazero_sTrue_ns400_upc10_rk4.0_ew0.01_finetuneflat_lr0001_vw15_rn01_'
                 '600grid_diverse_gs10_mp5_prune_absact_obsfix_rewfix_ptree_spmod_qnorm_angled7_seed0') /
                'ckpt' / 'ckpt_best_eval1.pth.tar')
DEFAULT_MATRIX = HERE / 'calibration' / 'transformation_matrix.csv'

RECT_SIZE = (700, 500)
SQUARE_SIZE = 500
WORKSPACE_M = 0.5
IMAGE_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


# ─────────────────────────────────────────────────────────────────────────────
# Image -> grid
# ─────────────────────────────────────────────────────────────────────────────

class ImageToGrid:
    """transform_raw_image_to_grid_aruco, with optional cleaning of the mask before the downsampling."""

    def __init__(self, matrix_path, grid_size, push_width, value_thresh=None, background=None, min_density=0.0):
        self.matrix = np.loadtxt(matrix_path, delimiter=',')
        self.min_density = min_density
        self.preprocess = PreprocessEnvironment(
            boundary_points=_build_boundary_points(grid_size), push_width=push_width,
            stochasticity=True, grid_size=grid_size, binary_grid=False)
        if value_thresh is not None:
            # Same test as hsv_binary_mask (HSV value = max channel), other threshold
            self.preprocess.hsv_binary_mask = lambda img: (img.max(axis=2) <= value_thresh).astype(float)

        info_path = Path(matrix_path).parent / 'calibration_info.json'
        self.image_size = None
        if info_path.is_file():
            self.image_size = tuple(json.loads(info_path.read_text())['image_size'])
        else:
            print(f'WARNING: no {info_path.name} next to the matrix, image size is not checked.')

        self.ignore = None
        if background is not None:
            dark = (self._mask(self.load(background)) > 0).astype(np.uint8)
            self.ignore = cv2.dilate(dark, np.ones((5, 5), np.uint8)) > 0
            print(f'Background photo: {100 * self.ignore.mean():.2f}% of the workspace is ignored.')

    def load(self, path):
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f'cannot read image {path}')
        size = (image.shape[1], image.shape[0])
        if self.image_size is not None and size != self.image_size:
            raise ValueError(f'image size {size} is not the calibration size {self.image_size}')
        return image

    def _mask(self, image):
        return self.preprocess.transform_raw_image_to_binary_mask_aruco(
            image, self.matrix, rect_size=RECT_SIZE, square_size=SQUARE_SIZE)

    def __call__(self, path):
        """Return the images of all stages and the grid."""
        image = self.load(path)
        warped = cv2.warpPerspective(image, self.matrix, RECT_SIZE)
        mask = self._mask(image)
        if self.ignore is not None:
            mask = np.where(self.ignore, 0.0, mask)
        grid, _ = self.preprocess.binary_img_to_grid(cv2.flip(mask, 0))
        grid[grid < self.min_density] = 0.0
        return dict(raw=image, warped=warped, topdown=warped[:SQUARE_SIZE, :SQUARE_SIZE].copy(),
                    mask=mask, grid=grid.astype(np.float32))


# ─────────────────────────────────────────────────────────────────────────────
# Push -> robot path (same conventions as Mcts_offline_main.py)
# ─────────────────────────────────────────────────────────────────────────────

def transformation_from_global_to_robot_base_coordinates(global_pos):
    x_base, y_base = 0.36, 0.845  # Robot base position in global coordinates
    theta_base = np.pi            # Robot base orientation in radians
    x_global, y_global = global_pos
    x_robot = (x_global - x_base) * np.cos(theta_base) + (y_global - y_base) * np.sin(theta_base)
    y_robot = -(x_global - x_base) * np.sin(theta_base) + (y_global - y_base) * np.cos(theta_base)
    return x_robot, y_robot


def blade_yaw_deg(alpha, shovel, yaw_sign, yaw_offset_deg):
    """Robot yaw: push direction + blade angle. A 'right' blade is rotated CCW seen from above,
    as in the push model and its drawing."""
    theta_deg, side = SHOVEL_GEOM[shovel]
    return float(np.degrees(alpha) + yaw_sign * side * theta_deg + yaw_offset_deg)


def wrap_yaw(yaw, mode, previous):
    """Same orientation, other number in the csv (--yaw_wrap):
    '360' = [0, 360), '180' = [-180, 180), 'nearest' = less than half a turn from the previous yaw
    (can leave the [-180, 180] range)."""
    if mode == 'nearest':
        return float(previous + (yaw - previous + 180.0) % 360.0 - 180.0)
    if mode == '180':
        return float((yaw + 180.0) % 360.0 - 180.0)
    return float(yaw % 360.0)


def build_push_path(push_env, s_before, delta_s, theta, yaw, last_pose):
    """[(normed point, yaw deg)]: last pose, boundary corner(s) with the old yaw, push start, push end."""
    n = push_env.boundary_len
    start_idx = push_env._resolve_push_start_idx(s_before, delta_s)
    # find_boundry_corners_in_ds_path needs a signed RELATIVE step; take the shorter way,
    # like the path length in the environment.
    d = int((start_idx - s_before) % n)
    if d > n // 2:
        d -= n

    path = [(np.asarray(last_pose[0], dtype=float), float(last_pose[1]))]
    for corner in push_env.find_boundry_corners_in_ds_path(s_before, d):
        if corner is not None:
            path.append((np.asarray(corner, dtype=float), path[0][1]))
    start_point, end_point, _ = push_env.transform_push_to_normed_world(s_before, delta_s, theta)
    path.append((start_point, yaw))
    path.append((end_point, yaw))

    # drop repeated identical poses (push starts where the arm already is, or exactly at a corner)
    clean = [path[0]]
    for point, y in path[1:]:
        if not (np.allclose(point, clean[-1][0]) and np.isclose(y, clean[-1][1])):
            clean.append((point, y))
    return clean


def write_robot_csv(robot_path, csv_path, z, lift_z=None):
    """lift_z=None: all the rows at z. Otherwise the arm moves and turns at lift_z up to the push start,
    goes down to z, pushes, and goes up again at the push end."""
    if lift_z is None:
        rows = [(p, yaw, z) for p, yaw in robot_path]
    else:
        push_start, push_end = robot_path[-2], robot_path[-1]    # the last two points are always the push
        rows = [(p, yaw, lift_z) for p, yaw in robot_path[:-1]]
        rows += [(*push_start, z), (*push_end, z), (*push_end, lift_z)]
    lines = ['x  , y  , z    , ro , pi , ya , planner_type, execute, left_angle, right_angle']
    for (x, y), yaw, height in rows:
        lines.append(f'{x},{y},{height},180,0,{yaw},cartesian,true,45,30')
    Path(csv_path).write_text('\n'.join(lines))


# ─────────────────────────────────────────────────────────────────────────────
# Planning
# ─────────────────────────────────────────────────────────────────────────────

def encode_board(state, grid):
    """Same layout as PushLightZeroEnv._encode_board_state."""
    header = [state['s_idx'], state['num_pushes'], state['length'],
              state['len_pushes'], state['len_path'], state['total_occupied']]
    return np.concatenate([np.array(header, dtype=np.float32), grid.astype(np.float32).ravel()])


def plan_push(env, policy_eval, state, grid):
    """Plan one push from the photo grid. Returns the push and the simulator's next state."""
    obs = env.reset(init_state=encode_board(state, grid))
    push_env = env.push_env
    policy_eval.reset([0])
    t0 = time.perf_counter()
    action = int(policy_eval.forward({0: obs})[0]['action'])
    plan_time = time.perf_counter() - t0

    delta_s, theta, shovel = push_env._decode_action(action)
    start, end, alpha = push_env.transform_push_to_normed_world(state['s_idx'], delta_s, theta)
    env.step(action)
    next_state = push_env.current_state

    push = dict(action=action, delta_s=int(delta_s), theta=float(theta), shovel=shovel,
                start=[float(v) for v in start], end=[float(v) for v in end], alpha=float(alpha),
                plan_time=plan_time, pred_coverage=float(push_env.compute_coverage(next_state['grid_mask'])))
    return push, next_state


# ─────────────────────────────────────────────────────────────────────────────
# Plots
# ─────────────────────────────────────────────────────────────────────────────

def finish_figure(fig, path, show):
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    if show:
        print(f'Showing {Path(path).name} (close the window to continue)')
        plt.show()
    plt.close(fig)


def rgb(image):
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def draw_topdown(ax, topdown, grid, title):
    """Top-down photo in normed coordinates ((0,0) = bottom-left), with the grid lines."""
    if topdown is None:     # --simulate, no photo for this step
        draw_grid(ax, grid, title, values=False)
        return
    ax.imshow(rgb(topdown), extent=(0, 1, 0, 1))
    for v in np.linspace(0, 1, grid.shape[0] + 1):
        ax.axvline(v, color='tab:blue', lw=0.5, alpha=0.6)
        ax.axhline(v, color='tab:blue', lw=0.5, alpha=0.6)
    ax.set_title(title)


def draw_grid(ax, grid, title, values=True):
    """grid[i, j]: i = x (right), j = y (up)."""
    n = grid.shape[0]
    ax.imshow(grid.T, origin='lower', extent=(0, 1, 0, 1), cmap='Greys', vmin=0.0, vmax=1.0)
    ax.set_xticks(np.linspace(0, 1, n + 1))
    ax.set_yticks(np.linspace(0, 1, n + 1))
    ax.tick_params(labelsize=6)
    ax.grid(color='tab:blue', lw=0.5, alpha=0.4)
    if values:
        for i in range(n):
            for j in range(n):
                if grid[i, j] >= 0.005:
                    ax.text((i + 0.5) / n, (j + 0.5) / n, f'{grid[i, j]:.2f}',
                            color='red', ha='center', va='center', fontsize=7)
    ax.set_title(title)


def draw_push(ax, push, blade_width, color='tab:orange'):
    """Push arrow, swath limits, and the blade at the start of the push (thick line)."""
    start, end = np.array(push['start']), np.array(push['end'])
    side = blade_width / 2 * np.array([-np.sin(push['alpha']), np.cos(push['alpha'])])
    for s in (side, -side):
        ax.plot(*zip(start + s, end + s), color=color, ls='--', lw=1)
    ax.annotate('', xy=end, xytext=start, arrowprops=dict(arrowstyle='->', color=color, lw=2.5))
    theta_deg, sign = SHOVEL_GEOM[push['shovel']]
    blade_dir = push['alpha'] + np.radians(sign * theta_deg)
    blade = blade_width / 2 * np.array([-np.sin(blade_dir), np.cos(blade_dir)])
    ax.plot(*zip(start - blade, start + blade), color='red', lw=4)
    ax.set_xlim(-0.12, 1.12)
    ax.set_ylim(-0.12, 1.12)


def plot_observation(obs, coverage, path, show):
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    ax = axes.ravel()
    ax[0].imshow(rgb(obs['raw']))
    ax[0].set_title('1. raw photo')
    ax[1].imshow(rgb(obs['warped']))
    ax[1].axvline(SQUARE_SIZE, color='red')
    ax[1].set_title('2. top-down view (red = workspace limit)')
    draw_topdown(ax[2], obs['topdown'], obs['grid'], '3. workspace')
    ax[3].imshow(obs['mask'], cmap='gray', vmin=0, vmax=1)
    ax[3].set_title('4. mask (white = material)')
    draw_grid(ax[4], obs['grid'], f"5. grid (total = {obs['grid'].sum():.3f} cells)")
    ax[5].axis('off')
    ax[5].text(0.5, 0.5, f'coverage\n{100 * coverage:.2f}%', ha='center', va='center', fontsize=26)
    finish_figure(fig, path, show)


def plot_comparison(real, predicted, push, coverage, path, show):
    fig, axes = plt.subplots(1, 2, figsize=(12, 6))
    draw_grid(axes[0], predicted, f"predicted (coverage {100 * push['pred_coverage']:.1f}%)")
    draw_grid(axes[1], real, f'observed (coverage {100 * coverage:.1f}%)')
    finish_figure(fig, path, show)


def plot_plan(topdown, grid, pred_grid, push, normed_path, blade_width, step, coverage, path, show):
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.5))
    draw_grid(axes[0], grid, f"push {step + 1}: {push['shovel']} (coverage {100 * coverage:.1f}%)")
    draw_push(axes[0], push, blade_width)
    draw_grid(axes[1], pred_grid, f"predicted after the push (coverage {100 * push['pred_coverage']:.1f}%)")
    draw_topdown(axes[2], topdown, grid, 'arm path (red line = blade at the push start)')
    draw_push(axes[2], push, blade_width)
    points = np.array([p for p, _ in normed_path])
    axes[2].plot(points[:, 0], points[:, 1], 'o-', color='lime', lw=1.5, ms=5)
    for k, (p, yaw) in enumerate(normed_path):
        axes[2].annotate(f'{k}: {yaw:.0f} deg', p, xytext=(5, 5 + 11 * (k % 3)), textcoords='offset points',
                         fontsize=9, bbox=dict(boxstyle='round,pad=0.15', fc='white', alpha=0.8, lw=0))
    finish_figure(fig, path, show)


def plot_episode(out_dir, state, blade_width, title, show):
    """Top row: photos. Bottom row: grids with the push that was planned on them."""
    n = len(state['coverages'])
    fig, axes = plt.subplots(2, n, figsize=(4.2 * n, 9), squeeze=False)
    for k in range(n):
        step_dir = out_dir / f'step_{k:02d}'
        real_path = step_dir / 'grid_real.npy'
        grid = np.load(real_path if real_path.is_file() else step_dir / 'grid_sim.npy')
        topdown_path = step_dir / 'topdown.png'
        name = 'start' if k == 0 else f'after push {k}'
        if topdown_path.is_file():
            draw_topdown(axes[0, k], cv2.imread(str(topdown_path)), grid, name)
        else:
            axes[0, k].axis('off')
            axes[0, k].set_title(f'{name} (simulated)')
        draw_grid(axes[1, k], grid, f"coverage {100 * state['coverages'][k]:.1f}%", values=False)
        if k < len(state['pushes']):
            draw_push(axes[1, k], state['pushes'][k], blade_width)
    fig.suptitle(title)
    finish_figure(fig, out_dir / 'episode.png', show)


# ─────────────────────────────────────────────────────────────────────────────
# Interaction
# ─────────────────────────────────────────────────────────────────────────────

class StopEpisode(Exception):
    pass


class Log:
    """Copy everything that is printed to a file."""

    def __init__(self, path):
        self.file = open(path, 'a', encoding='utf-8')
        self.stdout = sys.stdout

    def write(self, text):
        self.stdout.write(text)
        self.file.write(text)
        self.file.flush()

    def flush(self):
        self.stdout.flush()

    def __getattr__(self, name):
        return getattr(self.stdout, name)


def ask(text):
    answer = input(text).strip().strip('"').strip("'")
    if answer.lower() == 'q':
        raise StopEpisode
    return answer


def choose_photo(images_dir, last_photo):
    """Enter = newest photo in images_dir, or a typed path."""
    while True:
        hint = f'Enter = newest photo in {images_dir}, or a photo path' if images_dir else 'photo path'
        answer = ask(f'\n[photo] {hint} (q = stop): ')
        if answer:
            path = Path(answer)
            if not path.is_file() and images_dir and (Path(images_dir) / answer).is_file():
                path = Path(images_dir) / answer
        elif images_dir:
            files = [f for f in Path(images_dir).iterdir() if f.suffix.lower() in IMAGE_EXT]
            if not files:
                print(f'No images in {images_dir}')
                continue
            path = max(files, key=lambda f: f.stat().st_mtime)
        else:
            continue
        if not path.is_file():
            print(f'Not found: {path}')
            continue
        if last_photo and path.resolve() == Path(last_photo).resolve():
            print(f'{path.name} was already used for the previous step. Take a new photo.')
            continue
        return path


def observe(args, to_grid, step_dir, state, first_image):
    """Photo -> grid. Shows and saves all the stages, and asks to confirm them."""
    while True:
        photo = Path(first_image) if first_image else choose_photo(args.images_dir, state['last_photo'])
        first_image = None
        try:
            obs = to_grid(photo)
        except (ValueError, cv2.error) as e:
            print(f'ERROR: {e}')
            if args.simulate:
                raise SystemExit(1)
            continue
        grid = obs['grid']
        total = state['total_occupied'] or float(grid.sum())
        coverage = float(1.0 - grid.sum() / total) if total > 0 else 0.0
        print(f'Photo {photo}\n  material = {grid.sum():.3f} cells in {np.count_nonzero(grid)} grid cells, '
              f'coverage = {100 * coverage:.2f}%')

        for old in step_dir.glob('raw.*'):
            old.unlink()
        shutil.copy(photo, step_dir / f'raw{photo.suffix.lower()}')
        cv2.imwrite(str(step_dir / 'warped.png'), obs['warped'])
        cv2.imwrite(str(step_dir / 'topdown.png'), obs['topdown'])
        cv2.imwrite(str(step_dir / 'mask.png'), (obs['mask'] * 255).astype(np.uint8))
        plot_observation(obs, coverage, step_dir / 'observe.png', args.show)

        if not args.simulate and ask(f"Is the grid OK ({step_dir / 'observe.png'})?  "
                                     'Enter = yes, r = other photo, q = stop: ').lower() == 'r':
            continue
        state['last_photo'] = str(photo)
        return obs


# ─────────────────────────────────────────────────────────────────────────────
# Results
# ─────────────────────────────────────────────────────────────────────────────

RESULT_FIELDS = ['name', 'date', 'simulated', 'ckpt', 'num_simulations', 'success', 'coverage', 'pushes',
                 'length', 'length_m', 'push_length_m', 'travel_length_m', 'return', 'mean_plan_time',
                 'coverage_per_step', 'shovels', 'note']

PUSH_FIELDS = ['push', 'time', 'shovel', 'delta_s', 'theta_deg', 'direction_deg', 'yaw_deg', 'plan_time',
               'coverage_before', 'pred_coverage', 'coverage_after', 'push_length_m', 'travel_length_m',
               'total_length']


def write_pushes_csv(path, pushes):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=PUSH_FIELDS, extrasaction='ignore')
        w.writeheader()
        w.writerows(pushes)


def append_result(path, row):
    new = not path.is_file()
    with open(path, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=RESULT_FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)


def print_summary(path, ckpt):
    """Mean over all the real (not simulated) episodes of this checkpoint."""
    with open(path, newline='', encoding='utf-8') as f:
        rows = [r for r in csv.DictReader(f) if r['simulated'] == '0' and r['ckpt'] == ckpt]
    if not rows:
        return
    print(f'\nAll real episodes with this checkpoint (n={len(rows)}):')
    for key, label, scale, unit in (('success', 'Success rate', 100, '%'), ('coverage', 'Coverage', 100, '%'),
                                    ('pushes', 'Num pushes', 1, ''), ('length', 'Path length', 1, ' cells'),
                                    ('length_m', 'Path length', 1, ' m'), ('return', 'Return', 1, ''),
                                    ('mean_plan_time', 'Plan time / push', 1, ' s')):
        values = scale * np.array([float(r[key]) for r in rows])
        print(f'  {label:<17} {values.mean():8.3f} +- {values.std():.3f}{unit}')


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def parse_args():
    parser = argparse.ArgumentParser(description='Online AlphaZero evaluation on the real robot.')
    parser.add_argument('--ckpt',            default=str(DEFAULT_CKPT), help='Default: the angled-shovel model')
    parser.add_argument('--config',          default=None, help='total_config.py (default: found next to the ckpt)')
    parser.add_argument('--matrix',          default=str(DEFAULT_MATRIX), help='Default: calibration/transformation_matrix.csv')
    parser.add_argument('--images_dir',      default=None, help='Folder where the camera saves the photos')
    parser.add_argument('--image',           default=None, help='First photo (otherwise it is asked for)')
    parser.add_argument('--num_simulations', type=int, default=800)
    parser.add_argument('--name',            required=True, help='Episode name, e.g. pile_01')
    parser.add_argument('--note',            default='', help='Free text, saved with the results')
    parser.add_argument('--out_dir',         default=str(HERE / 'results'))
    parser.add_argument('--resume',          action='store_true', help='Continue a stopped episode')
    parser.add_argument('--simulate',        action='store_true', help='Dry run: next grids come from the simulator')
    parser.add_argument('--no_show',         dest='show', action='store_false', help='Only save the plots')
    parser.add_argument('--seed',            type=int, default=42)
    # image cleaning (all off by default = exactly transform_raw_image_to_grid_aruco)
    parser.add_argument('--value_thresh',    type=int, default=None, help='Dark threshold 0-255 (default: 130 from the preprocess file)')
    parser.add_argument('--background',      default=None, help='Photo of the EMPTY table; its dark pixels (tape, stains) are ignored')
    parser.add_argument('--min_density',     type=float, default=0.0, help='Set cells below this density to 0')
    # robot
    parser.add_argument('--z',               type=float, default=0.045, help='Height during the push (m)')
    parser.add_argument('--lift_z',          type=float, default=None,
                        help='Height between pushes (m), e.g. 0.12. Default: no lift, everything at --z')
    parser.add_argument('--yaw_sign',        type=int, choices=(1, -1), default=1, help='-1 if the angled blade turns to the wrong side')
    parser.add_argument('--yaw_offset_deg',  type=float, default=0.0, help='Constant added to every yaw')
    parser.add_argument('--yaw_wrap',        choices=('360', '180', 'nearest'), default='360',
                        help="How the yaw is written: 360 = [0, 360), 180 = [-180, 180), nearest = closest to the previous yaw")
    args = parser.parse_args()

    if args.simulate and not args.image:
        parser.error('--simulate needs --image')
    if args.simulate and args.resume:
        parser.error('--simulate cannot be combined with --resume')
    if args.lift_z is not None and args.lift_z <= args.z:
        parser.error(f'--lift_z ({args.lift_z}) must be higher than --z ({args.z})')
    if not Path(args.ckpt).is_file():
        parser.error(f'checkpoint not found: {args.ckpt}')
    if not Path(args.matrix).is_file():
        parser.error(f'matrix not found: {args.matrix}\nRun calibrate_camera_aruco first, or pass --matrix.')
    return args


def run_episode(args, out_dir, state):
    session_path = out_dir / 'session.json'

    # ── model ────────────────────────────────────────────────────────────────
    config_path = args.config or find_saved_config(args.ckpt)
    if config_path is None:
        sys.exit('No total_config.py found next to the checkpoint; pass --config.')
    policy_eval, cfg = load_alphazero_policy(args.ckpt, args.num_simulations, config_path=str(config_path))
    max_pushes, thresh = int(cfg.env.max_pushes), float(cfg.env.coverage_thresh)
    grid_size, blade_width = int(cfg.env.grid_size), float(cfg.env.push_width)
    blade_m = blade_width * WORKSPACE_M
    cell_m = WORKSPACE_M / grid_size
    print(f"\nCheckpoint: {args.ckpt}\nConfig:     {config_path}\n"
          f"grid={grid_size}  max_pushes={max_pushes}  coverage_thresh={thresh}  "
          f"angled_shovel={bool(cfg.env.get('enable_angled_shovel', False))}  "
          f"absolute_actions={bool(cfg.env.get('absolute_actions', False))}  simulations={args.num_simulations}\n"
          f"Blade width the model was trained with: {blade_m:.3f} m")

    to_grid = ImageToGrid(args.matrix, grid_size, blade_width, args.value_thresh, args.background, args.min_density)

    if not args.resume:
        (out_dir / 'run_info.json').write_text(json.dumps(
            dict(date=time.strftime('%Y-%m-%d %H:%M:%S'), args=vars(args), config=str(config_path),
                 env=dict(cfg.env)), indent=2, default=str))
        calib_dir = out_dir / 'calibration'
        calib_dir.mkdir(exist_ok=True)
        for f in (Path(args.matrix), Path(args.matrix).parent / 'calibration_info.json'):
            if f.is_file():
                shutil.copy(f, calib_dir / f.name)
        if args.background:
            shutil.copy(args.background, calib_dir / f'background{Path(args.background).suffix}')

    env = None
    sim_grid = None
    first_image = args.image

    while True:
        # ── 1. observe ───────────────────────────────────────────────────────
        step = state['num_pushes']
        step_dir = out_dir / f'step_{step:02d}'
        step_dir.mkdir(exist_ok=True)
        print(f"\n{'═' * 80}\n  {args.name}: after {step} push(es)\n{'═' * 80}")
        if sim_grid is not None:
            grid, topdown, grid_name = sim_grid, None, 'grid_sim'
        else:
            obs = observe(args, to_grid, step_dir, state, first_image)
            grid, topdown, grid_name = obs['grid'], obs['topdown'], 'grid_real'
            first_image = None
        np.save(step_dir / f'{grid_name}.npy', grid)
        np.savetxt(step_dir / f'{grid_name}.csv', grid, delimiter=',', fmt='%.5f')

        if state['total_occupied'] is None:
            if grid.sum() <= 0:
                sys.exit('No material found in the first photo.')
            state['total_occupied'] = float(grid.sum())
        coverage = float(1.0 - grid.sum() / state['total_occupied'])
        state['coverages'] = state['coverages'][:step] + [coverage]
        print(f'Coverage: {100 * coverage:.2f}%')

        # ── 2. show next to the prediction of the previous push ──────────────
        if step > 0:
            last = state['pushes'][step - 1]
            last['coverage_after'] = coverage
            print(f"Predicted coverage was {100 * last['pred_coverage']:.2f}%")
            if not args.simulate:   # in --simulate the prediction IS the next grid
                predicted = np.load(out_dir / f'step_{step - 1:02d}' / 'grid_pred.npy')
                plot_comparison(grid, predicted, last, coverage, step_dir / 'compare.png', args.show)
            write_pushes_csv(out_dir / 'pushes.csv', state['pushes'])

        if env is None:
            env_cfg = EasyDict(deepcopy(cfg.env))
            env_cfg.multi_initial_grids_path = None
            # the constructor needs a non-empty grid; the real state is set in plan_push
            env_cfg.initial_grid_path = str(out_dir / 'step_00' / 'grid_real.npy')
            env = PushLightZeroEnv(env_cfg)
        push_env = env.push_env

        # ── 3. finished? ─────────────────────────────────────────────────────
        if step > 0 and (coverage >= thresh or step >= max_pushes):
            break

        # ── 4. plan one push ─────────────────────────────────────────────────
        print(f"Planning push {step + 1} from s_idx={state['s_idx']} ...")
        push, next_state = plan_push(env, policy_eval, state, grid)
        pred_grid = np.asarray(next_state['grid_mask'], dtype=np.float32).copy()
        yaw = wrap_yaw(blade_yaw_deg(push['alpha'], push['shovel'], args.yaw_sign, args.yaw_offset_deg),
                       args.yaw_wrap, state['last_pose'][1])
        push.update(push=step + 1, time=time.strftime('%Y-%m-%d %H:%M:%S'), yaw_deg=yaw,
                    theta_deg=float(np.degrees(push['theta'])), direction_deg=float(np.degrees(push['alpha'])),
                    coverage_before=coverage,
                    push_length_m=float(next_state['len_pushes'] - state['len_pushes']) * cell_m,
                    travel_length_m=float(next_state['len_path'] - state['len_path']) * cell_m,
                    total_length=float(next_state['length']))
        blade_angle = SHOVEL_GEOM[push['shovel']][0]
        print(f"Planning took: {push['plan_time']:.2f} seconds")
        print(f"Push {step + 1}: Start idx={state['s_idx']}, delta_s={push['delta_s']}, "
              f"theta={push['theta_deg']:.1f} deg, shovel={push['shovel']}")
        print(f"  push direction = {push['direction_deg']:.1f} deg, robot yaw = {yaw:.1f} deg, "
              f"blade width across the push = {1000 * blade_m * np.cos(np.radians(blade_angle)):.0f} mm")
        print(f"  predicted coverage: {100 * push['pred_coverage']:.2f}%   "
              f"length so far: {next_state['length']:.2f} cells = {next_state['length'] * cell_m:.3f} m")

        # ── 5. robot path ────────────────────────────────────────────────────
        normed_path = build_push_path(push_env, state['s_idx'], push['delta_s'], push['theta'],
                                      yaw, state['last_pose'])
        global_path = [(push_env.transform_normed_world_to_global(p), y) for p, y in normed_path]
        robot_path = [(transformation_from_global_to_robot_base_coordinates(p), y) for p, y in global_path]
        for label, key, path in (('Normed', 'normed_path', normed_path), ('Global', 'global_path', global_path),
                                 ('Robot base', 'robot_path', robot_path)):
            print(f'{label} path: ' + '  ->  '.join(f'({p[0]:.3f}, {p[1]:.3f}, {y:.1f} deg)' for p, y in path))
            push[key] = [[float(p[0]), float(p[1]), float(y)] for p, y in path]    # x, y, yaw

        # ── 6. save, and carry the arm position and path length to the next step
        csv_path = step_dir / 'robot_path.csv'
        write_robot_csv(robot_path, csv_path, args.z, args.lift_z)
        shutil.copy(csv_path, out_dir / 'robot_path.csv')    # always the latest push
        np.save(step_dir / 'grid_pred.npy', pred_grid)
        (step_dir / 'push.json').write_text(json.dumps(push, indent=2))
        state.update(s_idx=int(next_state['s_idx']), num_pushes=int(next_state['num_pushes']),
                     length=float(next_state['length']), len_pushes=float(next_state['len_pushes']),
                     len_path=float(next_state['len_path']), last_pose=[push['end'], yaw])
        state['pushes'].append(push)
        session_path.write_text(json.dumps(state, indent=2))
        write_pushes_csv(out_dir / 'pushes.csv', state['pushes'])

        plot_plan(topdown, grid, pred_grid, push, normed_path, blade_width, step, coverage,
                  step_dir / 'plan.png', args.show)
        print(f"\nCSV path:  {csv_path}\nPlan plot: {step_dir / 'plan.png'}")

        if args.simulate:
            sim_grid = pred_grid
        else:
            print('\n>>> Run this csv on the robot, move the arm out of the camera view, take a new photo.')

    # ── results ──────────────────────────────────────────────────────────────
    final = dict(num_pushes=state['num_pushes'], length=state['length'])
    episode_return = float(push_env.get_terminal_reward(final, final, coverage))
    success = int(coverage >= thresh)
    pushes = state['pushes']
    result = {
        'name': args.name, 'date': time.strftime('%Y-%m-%d %H:%M'), 'simulated': int(args.simulate),
        'ckpt': args.ckpt, 'num_simulations': args.num_simulations, 'success': success,
        'coverage': round(coverage, 4), 'pushes': state['num_pushes'], 'length': round(state['length'], 3),
        'length_m': round(state['length'] * cell_m, 4),
        'push_length_m': round(state['len_pushes'] * cell_m, 4),
        'travel_length_m': round(state['len_path'] * cell_m, 4),
        'return': round(episode_return, 4),
        'mean_plan_time': round(float(np.mean([p['plan_time'] for p in pushes])), 3),
        'coverage_per_step': ' '.join(f'{c:.4f}' for c in state['coverages']),
        'shovels': ' '.join(p['shovel'] for p in pushes),
        'note': args.note,
    }
    state['finished'] = True
    session_path.write_text(json.dumps(state, indent=2))
    (out_dir / 'result.json').write_text(json.dumps(result, indent=2))
    results_path = out_dir.parent / 'real_robot_results.csv'
    append_result(results_path, result)

    verdict = 'SUCCESS' if success else 'coverage threshold NOT reached'
    print(f"\n{'═' * 80}\n  {args.name} finished: {verdict}\n{'═' * 80}")
    print(f"  Coverage:          {100 * coverage:.2f}%   (per step: "
          + ' -> '.join(f'{100 * c:.1f}' for c in state['coverages']) + ')')
    print(f"  Num pushes:        {state['num_pushes']}   ({result['shovels']})")
    print(f"  Path length:       {state['length']:.2f} cells = {result['length_m']:.3f} m   "
          f"(pushing {result['push_length_m']:.3f} m, moving {result['travel_length_m']:.3f} m)")
    print(f"  Return:            {episode_return:.3f}")
    print(f"  Plan time / push:  {result['mean_plan_time']:.2f} s")
    print(f'  Saved in {out_dir}\n  Added to {results_path}')
    print_summary(results_path, args.ckpt)
    plot_episode(out_dir, state, blade_width,
                 f"{args.name}: {verdict}, coverage {100 * coverage:.1f}%, {state['num_pushes']} pushes, "
                 f"{result['length_m']:.2f} m", args.show)


def main():
    args = parse_args()
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    out_dir = Path(args.out_dir).resolve() / args.name
    session_path = out_dir / 'session.json'
    if args.resume:
        if not session_path.is_file():
            sys.exit(f'Nothing to resume in {out_dir}.')
        state = json.loads(session_path.read_text())
        if state['finished']:
            sys.exit(f'{args.name} is already finished.')
    else:
        if session_path.is_file():
            sys.exit(f'{out_dir} already has an episode. Use another --name, or --resume.')
        state = dict(s_idx=0, num_pushes=0, length=0.0, len_pushes=0.0, len_path=0.0, total_occupied=None,
                     last_pose=[[0.0, 0.0], wrap_yaw(args.yaw_offset_deg, args.yaw_wrap, 0.0)], last_photo=None,
                     coverages=[], pushes=[], finished=False)
    out_dir.mkdir(parents=True, exist_ok=True)

    sys.stdout = Log(out_dir / 'log.txt')
    try:
        if args.resume:
            print(f"Resumed {args.name}: {state['num_pushes']} push(es) done.")
        run_episode(args, out_dir, state)
    except StopEpisode:
        if state['num_pushes'] > 0:
            print('\nStopped. Continue with the same command plus --resume (without --image).')
        else:
            print('\nStopped before the first push. Start again with the same command.')
    finally:
        sys.stdout = sys.stdout.stdout


if __name__ == '__main__':
    main()
