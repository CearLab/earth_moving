"""
One-time camera calibration with 4 ArUco markers (DICT_4X4_50).

Takes one photo of the EMPTY workspace with the 4 markers and saves the perspective
matrix used by PreprocessEnvironment.transform_raw_image_to_grid_aruco.

calibrate_camera_aruco.ipynb does the same thing stage by stage, with plots, and saves the same files.

Marker ids in the top-down view:   0 = top-left      1 = top-right
                                   3 = bottom-left   2 = bottom-right

Usage:
    python calibrate_camera_aruco.py --image path/to/photo.jpg

Output (in --out_dir, default calibration/ next to this file):
    transformation_matrix.csv   the matrix (default --matrix of az_online_main.py)
    calibration_info.json       image size + marker centres
    calibration_preview.png     detected markers + top-down view + mask (CHECK IT)
    raw / markers / warped / topdown / mask images

The matrix is valid only while the camera does not move and the photo resolution is the same.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent          # clutter/eval/ur5_test
sys.path.append(str(HERE.parents[1] / 'mcts_vanilla_v1'))
from preprocess_environment_v1 import PreprocessEnvironment

RECT_SIZE = (700, 500)   # marker rectangle in the top-down view (pixels = mm)
SQUARE_SIZE = 500        # workspace square, cropped from the left side of the rectangle
X_BASE, Y_BASE = 0.36, 0.845   # robot base in the global frame (same as Mcts_offline_main.py)
DEFAULT_OUT_DIR = HERE / 'calibration'

MARKER_NAMES = {0: 'top-left', 1: 'top-right', 2: 'bottom-right', 3: 'bottom-left'}
MARKER_GLOBAL = {0: (0.0, 0.5), 1: (0.7, 0.5), 2: (0.7, 0.0), 3: (0.0, 0.0)}   # meters


def detect_marker_centers(image):
    """Return ({id: centre}, corners, ids) of the detected markers."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
    corners, ids, _ = detector.detectMarkers(image)
    centers = {}
    if ids is not None:
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            centers[int(marker_id)] = marker_corners.reshape(4, 2).mean(axis=0)
    return centers, corners, ids


def missing_markers(centers):
    return [f'{i} ({name})' for i, name in MARKER_NAMES.items() if i not in centers]


def compute_matrix(centers):
    w, h = RECT_SIZE
    src = np.array([centers[i] for i in (0, 1, 2, 3)], dtype=np.float32)
    dst = np.array([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], dtype=np.float32)
    return cv2.getPerspectiveTransform(src, dst)


def make_preprocess(grid_size=10):
    return PreprocessEnvironment(boundary_points=[], push_width=0.0, stochasticity=True, grid_size=grid_size)


def print_touch_check():
    print('Touch check: move the TCP over each marker CENTRE. Expected robot coordinates (m):')
    for i, name in MARKER_NAMES.items():
        x, y = MARKER_GLOBAL[i]
        print(f'  marker {i} ({name:<12})  x = {X_BASE - x:+.3f}   y = {Y_BASE - y:+.3f}')


def save_calibration(image_path, image, centers, corners, ids, matrix, out_dir=DEFAULT_OUT_DIR):
    """Save the matrix, the info file and an image of every stage. Returns the material mask."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savetxt(out_dir / 'transformation_matrix.csv', matrix, delimiter=',')
    with open(out_dir / 'calibration_info.json', 'w') as f:
        json.dump({
            'image': str(image_path),
            'image_size': [int(image.shape[1]), int(image.shape[0])],
            'marker_centers': {str(i): [float(v) for v in centers[i]] for i in MARKER_NAMES},
        }, f, indent=2)

    detected = cv2.aruco.drawDetectedMarkers(image.copy(), corners, ids)
    warped = cv2.warpPerspective(image, matrix, RECT_SIZE)
    mask = make_preprocess().transform_raw_image_to_binary_mask_aruco(
        image, matrix, rect_size=RECT_SIZE, square_size=SQUARE_SIZE)
    mask_img = (mask * 255).astype(np.uint8)
    for name, img in (('raw', image), ('markers', detected), ('warped', warped),
                      ('topdown', warped[:SQUARE_SIZE, :SQUARE_SIZE]), ('mask', mask_img)):
        cv2.imwrite(str(out_dir / f'{name}.png'), img)

    scale = RECT_SIZE[1] / detected.shape[0]
    small = cv2.resize(detected, (int(detected.shape[1] * scale), RECT_SIZE[1]))
    lined = warped.copy()
    cv2.line(lined, (SQUARE_SIZE, 0), (SQUARE_SIZE, RECT_SIZE[1] - 1), (0, 0, 255), 2)
    gap = np.full((RECT_SIZE[1], 10, 3), 255, dtype=np.uint8)
    cv2.imwrite(str(out_dir / 'calibration_preview.png'),
                np.hstack([small, gap, lined, gap, cv2.cvtColor(mask_img, cv2.COLOR_GRAY2BGR)]))
    print(f'Saved the matrix and the images of all stages in {out_dir}')
    return mask


def main():
    parser = argparse.ArgumentParser(description='One-time ArUco camera calibration.')
    parser.add_argument('--image', required=True, help='Photo of the empty workspace with the 4 markers')
    parser.add_argument('--out_dir', default=str(DEFAULT_OUT_DIR))
    args = parser.parse_args()

    image = cv2.imread(args.image)
    if image is None:
        raise FileNotFoundError(f'Cannot read image: {args.image}')

    centers, corners, ids = detect_marker_centers(image)
    print(f'Detected marker ids: {sorted(centers)}')
    missing = missing_markers(centers)
    if missing:
        raise SystemExit('Missing markers: ' + ', '.join(missing)
                         + '. Nothing was saved. Take another photo (no glare, markers fully visible).')

    mask = save_calibration(args.image, image, centers, corners, ids, compute_matrix(centers), args.out_dir)
    print('Check calibration_preview.png (photo | top-down view, red line = workspace limit | material mask).')
    print(f'Dark pixels in the workspace of this photo: {100 * mask.mean():.2f}%. If the table is empty, all of '
          f'it is markers / tape / stains that would be counted as material.\n')
    print_touch_check()
    print('\nNow remove or cover the markers (parts of 0 and 3 are inside the workspace), '
          'and do not move the camera.')


if __name__ == '__main__':
    main()
