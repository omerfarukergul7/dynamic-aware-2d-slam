"""CLI: compares a raw-scan and a filtered-scan occupancy map against a
ground-truth map (all map_server .pgm + .yaml pairs) and reports how many
cells each one gets wrong relative to ground truth.

The three maps come from independent Cartographer runs and therefore have
different pixel dimensions and origins (Cartographer trims each map to
whatever area was actually observed). Comparison is done in *world*
coordinates (meters), using each map's own resolution/origin to convert
pixel <-> world, not by assuming the three grids line up cell-for-cell.

Usage:
    compare_maps --ground-truth results/maps/ground_truth.yaml \\
                  --raw results/maps/raw.yaml \\
                  --filtered results/maps/filtered.yaml
"""
import argparse
import json
import os

import cv2
import numpy as np
import yaml

OCCUPIED = 1
FREE = 0
UNKNOWN = -1


def load_map(yaml_path: str) -> dict:
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    image_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    image = cv2.imread(image_path, cv2.IMREAD_UNCHANGED)
    if image is None:
        raise FileNotFoundError(f'Could not read map image: {image_path}')
    meta['image_data'] = image
    return meta


def classify(meta: dict) -> np.ndarray:
    """Returns an array of OCCUPIED/FREE/UNKNOWN per pixel, map_server convention."""
    pixels = meta['image_data'].astype(np.float64)
    occupancy = pixels / 255.0 if meta.get('negate', 0) else (255.0 - pixels) / 255.0
    occupied_thresh = meta.get('occupied_thresh', 0.65)
    free_thresh = meta.get('free_thresh', 0.25)

    result = np.full(pixels.shape, UNKNOWN, dtype=np.int8)
    result[occupancy > occupied_thresh] = OCCUPIED
    result[occupancy < free_thresh] = FREE
    return result


def pixel_centers_to_world(rows: np.ndarray, cols: np.ndarray, meta: dict):
    height = meta['image_data'].shape[0]
    resolution = meta['resolution']
    origin_x, origin_y = meta['origin'][0], meta['origin'][1]
    row_from_bottom = height - 1 - rows
    x = origin_x + (cols + 0.5) * resolution
    y = origin_y + (row_from_bottom + 0.5) * resolution
    return x, y


def world_to_pixel(x: np.ndarray, y: np.ndarray, meta: dict):
    height = meta['image_data'].shape[0]
    resolution = meta['resolution']
    origin_x, origin_y = meta['origin'][0], meta['origin'][1]
    cols = ((x - origin_x) / resolution).astype(int)
    row_from_bottom = ((y - origin_y) / resolution).astype(int)
    rows = height - 1 - row_from_bottom
    return rows, cols


def compare_against_ground_truth(candidate_meta: dict, gt_meta: dict) -> dict:
    """Compares `candidate` to `gt` over the region they both actually observed."""
    candidate_class = classify(candidate_meta)
    gt_class = classify(gt_meta)

    rows, cols = np.nonzero(candidate_class != UNKNOWN)
    candidate_values = candidate_class[rows, cols]

    x, y = pixel_centers_to_world(rows, cols, candidate_meta)
    gt_rows, gt_cols = world_to_pixel(x, y, gt_meta)

    gt_height, gt_width = gt_class.shape
    in_bounds = (
        (gt_rows >= 0) & (gt_rows < gt_height) & (gt_cols >= 0) & (gt_cols < gt_width)
    )
    gt_rows, gt_cols = gt_rows[in_bounds], gt_cols[in_bounds]
    candidate_values = candidate_values[in_bounds]

    gt_values = gt_class[gt_rows, gt_cols]
    known = gt_values != UNKNOWN
    gt_values = gt_values[known]
    candidate_values = candidate_values[known]

    total = int(gt_values.size)
    agree = int(np.sum(candidate_values == gt_values))
    false_occupied = int(np.sum((gt_values == FREE) & (candidate_values == OCCUPIED)))
    false_free = int(np.sum((gt_values == OCCUPIED) & (candidate_values == FREE)))
    gt_free_count = int(np.sum(gt_values == FREE))
    gt_occupied_count = int(np.sum(gt_values == OCCUPIED))

    occupied_intersection = int(np.sum((gt_values == OCCUPIED) & (candidate_values == OCCUPIED)))
    occupied_union = int(np.sum((gt_values == OCCUPIED) | (candidate_values == OCCUPIED)))

    return {
        'compared_cells': total,
        'agree': agree,
        'accuracy': agree / total if total else None,
        'occupied_iou': occupied_intersection / occupied_union if occupied_union else None,
        'false_occupied_ghost_cells': false_occupied,
        'ghost_rate': false_occupied / gt_free_count if gt_free_count else None,
        'false_free_missed_cells': false_free,
        'miss_rate': false_free / gt_occupied_count if gt_occupied_count else None,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-truth', required=True, help='Path to ground-truth map .yaml')
    parser.add_argument('--raw', required=True, help='Path to raw-scan SLAM map .yaml')
    parser.add_argument('--filtered', required=True, help='Path to filtered-scan SLAM map .yaml')
    parser.add_argument('--output', default=None, help='Optional path to write results as JSON')
    args = parser.parse_args()

    gt_meta = load_map(args.ground_truth)
    raw_meta = load_map(args.raw)
    filtered_meta = load_map(args.filtered)

    results = {
        'raw_vs_ground_truth': compare_against_ground_truth(raw_meta, gt_meta),
        'filtered_vs_ground_truth': compare_against_ground_truth(filtered_meta, gt_meta),
    }

    for label, metrics in results.items():
        print(f'\n{label}:')
        for key, value in metrics.items():
            if isinstance(value, float):
                print(f'  {key}: {value:.4f}')
            else:
                print(f'  {key}: {value}')

    ghost_raw = results['raw_vs_ground_truth']['false_occupied_ghost_cells']
    ghost_filtered = results['filtered_vs_ground_truth']['false_occupied_ghost_cells']
    print(f'\nGhost cells: raw={ghost_raw}, filtered={ghost_filtered} '
          f'({ghost_raw - ghost_filtered} fewer with filtering)')

    if args.output:
        os.makedirs(os.path.dirname(args.output), exist_ok=True)
        with open(args.output, 'w') as f:
            json.dump(results, f, indent=2)
        print(f'\nWrote {args.output}')


if __name__ == '__main__':
    main()
