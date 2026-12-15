"""CLI: compares two occupancy-grid maps (.pgm + .yaml, map_server format)
against a ground-truth map and reports accuracy metrics.

Filled in during Phase 7. Usage will be:

    compare_maps --ground-truth gt.yaml --raw raw.yaml --filtered filtered.yaml
"""
import argparse


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-truth', required=True, help='Path to ground-truth map .yaml')
    parser.add_argument('--raw', required=True, help='Path to raw-scan SLAM map .yaml')
    parser.add_argument('--filtered', required=True, help='Path to filtered-scan SLAM map .yaml')
    parser.parse_args()

    # Occupancy-grid diffing and metric computation implemented in Phase 7.
    raise NotImplementedError


if __name__ == '__main__':
    main()
