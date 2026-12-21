#!/usr/bin/env bash
# Run from the repository root with a built GTSAM solver.
set -euo pipefail
if (( $# < 1 || $# > 2 )); then
    echo "usage: bash slam/replay_cross.sh NEW_OUTPUT_DIR [KEYFRAME_CACHE]" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$1
mkdir -- "$out"
source_dir=results/slam/cross
if (( $# == 2 )); then
    python -m slam.cross_front "$2" "$out" --workers "${WORKERS:-4}"
    source_dir=$out
fi
python -m slam.cross_study "$out" --source "$source_dir"
python -m slam.cross_diagnostic "$out" --source "$source_dir"
