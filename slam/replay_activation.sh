#!/usr/bin/env bash
# Run from the repository root with the native solver built.
set -euo pipefail
if (( $# != 1 )); then
    echo "usage: bash slam/replay_activation.sh NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -- "$1"
python -m slam.activation_study "$1"
python -m slam.activation_emission "$1" --workers "${WORKERS:-4}"
