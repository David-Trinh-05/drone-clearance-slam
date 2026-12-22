#!/usr/bin/env bash
# Run from the repository root after building the native solver.
set -euo pipefail
if (( $# < 1 || $# > 2 )); then
    echo "usage: bash slam/replay_deskew.sh NEW_OUTPUT_DIR [TIMED_SWEEPS]" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$1
mkdir -- "$out"
source_dir=results/slam/deskew
if (( $# == 2 )); then
    python -m slam.deskew_front "$2" "$out" --workers "${WORKERS:-4}"
    source_dir=$out
fi
python -m slam.deskew_study "$out" --source "$source_dir"
