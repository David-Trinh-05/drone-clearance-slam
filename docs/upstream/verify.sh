#!/usr/bin/env bash
# Usage: bash docs/upstream/verify.sh PATH_TO_EVO_CLONE [--smoke]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../.."
revision=d50976ebc62cbcc8c962b1137ac02fb7e903b914
source_tree=$(realpath "${1:?supply a local evo checkout}")
work=$(mktemp -d)
printf 'Temporary checkouts and reports in %s\n' "$work"
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export HOME="$work/home"
mkdir -p "$HOME" "$work/original" "$work/candidate"
git -C "$source_tree" archive "$revision" | tar -x -C "$work/original"
cp -R "$work/original/." "$work/candidate/"
git -C "$work/candidate" apply --check "$here/evo-path.patch"
git -C "$work/candidate" apply "$here/evo-path.patch"

for tree in original candidate; do
    (
        cd "$work/$tree"
        export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
        python -c 'from evo.core import filters; from pathlib import Path; assert Path(filters.__file__).resolve() == Path("evo/core/filters.py").resolve()'
        python -m pytest -q test/test_*.py
        if [[ ${2:-} == --smoke ]]; then
            for suite in ape_rpe res traj; do
                python -u "test/${suite}_smoke_test.py" | tee "$work/$tree.$suite"
            done
        fi
    )
done
export PYTHONPATH="$work/candidate"
python "$here/check_pairs.py" "$work/original/evo/core/filters.py" | tee "$work/cases.json"
diff -u "$here/cases.json" "$work/cases.json"
python "$here/check_extremes.py" "$work/original/evo/core/filters.py" | tee "$work/extremes.json"
diff -u "$here/extremes.json" "$work/extremes.json"
python "$here/check_rpe.py" "$work/original" "$work/candidate" | tee "$work/cli.json"
python "$here/benchmark.py" "$work/original/evo/core/filters.py" "$work/trials.csv" --prefixes "$work/prefixes.csv"
python - "$here/trials.csv" "$work/trials.csv" <<'PY'
import csv
import sys

def signatures(path):
    with open(path) as f:
        return [(row["sequence"], row["delta_m"], row["pairs"], row["sha256"]) for row in csv.DictReader(f)]

if signatures(sys.argv[1]) != signatures(sys.argv[2]):
    raise SystemExit("Recorded path pair counts or digests changed")
print("Recorded pair counts and digests verified.")
PY
