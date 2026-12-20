#!/usr/bin/env bash
# Run from the repository root after building clearance_graph. No scan files needed.
set -euo pipefail
if (( $# != 2 )); then
  echo "Usage: bash slam/replay_calibration.sh DATA OUTPUT" >&2
  exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
archive=results/slam/calibration
data=$(realpath "$1")
output=$(realpath -m "$2")
if [[ ! -d "$data/dataset" || -e "$output" ]]; then
  echo "Expected DATA/dataset and a new output directory" >&2
  exit 2
fi
mkdir -p "$output"
ln -s "$data/dataset" "$output/dataset"
trap 'unlink "$output/dataset"' EXIT
python -m slam.yaw_model "$output" "$output/model.json"
python - "$archive" "$output" <<'PY'
import json
import math
from pathlib import Path
import sys

expected, actual = (json.loads((Path(p) / "model.json").read_text()) for p in sys.argv[1:])
for key, value in expected.items():
    if isinstance(value, float):
        match = math.isclose(value, actual[key], rel_tol=1e-9, abs_tol=1e-12)
    else:
        match = value == actual[key]
    if not match:
        raise SystemExit(f"Calibration mismatch in {key}")
PY
for name in kitti05 kitti07; do
  cp "$archive/$name.json" "$output/"
  python -m slam.yaw_study "$output" "$name" "$output"
done
python -m slam.yaw_report "$output"
python -m slam.yaw_distance "$output" "$output/distance.csv"
python -m slam.yaw_failure "$output"
for file in "$archive"/*.csv "$archive/decision.json"; do
  cmp "$file" "$output/$(basename "$file")"
done
echo "Reproduced the published tables and decision."
