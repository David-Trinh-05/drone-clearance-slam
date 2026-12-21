#!/usr/bin/env bash
# Run from the repository root.
set -euo pipefail
if (( $# < 1 || $# > 2 )); then
    echo "usage: bash slam/replay_place.sh NEW_OUTPUT_DIR [SCAN_CACHE_DIR]" >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$1
archive=results/slam/place
mkdir -- "$out"
python -m slam.place_study "$out"
if (( $# == 2 )); then
    python -m slam.place_registration "$out" "$2" --workers "${WORKERS:-2}"
else
    echo 'Reusing archived registration results. Supply scan caches to rerun ICP.'
    cp "$archive/registration.csv" "$out/"
fi
python -m slam.place_report "$out"
for file in "$archive"/{queries,aliases,registration,history,operating,summary,poses}.csv "$archive/decision.json"; do
    cmp "$file" "$out/${file##*/}"
done
echo "All seven tables and the decision match. Time measurements are separate."
