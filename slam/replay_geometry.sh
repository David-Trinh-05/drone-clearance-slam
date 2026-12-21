#!/usr/bin/env bash
# Run from the repository root with the native solver built.
set -euo pipefail
if (( $# < 2 || $# > 3 )); then
    echo "usage: bash slam/replay_geometry.sh KITTI_ROOT NEW_OUTPUT_DIR [FULL_SCAN_DIR]" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$2
mkdir -- "$out"
python -m slam.geometry_study "$1" "$out"
if (( $# == 3 )); then
    python -m slam.geometry_candidates "$1" "$3" "$out/candidates.csv"
    python -m slam.geometry_structure "$3" "$out"
else
    echo "Using archived candidate and surface audits for the confusion table."
    cp results/slam/geometry/{candidates,structure}.csv "$out/"
fi
python -m slam.geometry_report "$out"
