#!/usr/bin/env bash
# Run from the repository root after building clearance_graph.
set -euo pipefail
if (( $# < 2 || $# > 3 )); then
    echo "usage: bash slam/replay_temporal.sh KITTI_ROOT NEW_OUTPUT_DIR [FULL_SCAN_DIR]" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
archive=results/slam/temporal
out=$2
mkdir -- "$out"
extra=()
if (( $# == 3 )); then
    extra=(--full-scans "$3")
else
    echo "Compact replay uses archived candidate searches."
    cp "$archive"/kitti*-candidates.csv "$out/"
fi
python -m slam.temporal_study "$1" "$out" --workers "${WORKERS:-2}" "${extra[@]}"
python -m slam.temporal_report "$out"
for file in "$archive"/{kitti*.csv,confusion.csv,summary.csv,decision.json}; do
    cmp "$file" "$out/${file##*/}"
done
echo "All output files match the archive. Timing is measured separately."
