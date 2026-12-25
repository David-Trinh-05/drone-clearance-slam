"""Account for each additional vertical insertion and verify the archived controls."""

import argparse
import json
from pathlib import Path

import numpy as np

from slam.cross_data import ALL_FLIGHTS, VIRAL
from slam.height_front import ARCHIVE
from slam.height_study import CASES, verdict
from slam.observability_study import ARCHIVE as OLD
from slam.robust_report import rows, write


def audit(folder):
    scores = rows(folder / "scores.csv")
    events = rows(folder / "events.csv")
    if verdict(scores, events) != json.loads((folder / "decision.json").read_text()):
        raise ValueError("inconsistent decision")
    table = {(r["name"], r["case"], r["policy"]): r for r in scores}
    controls = [r for r in rows(OLD / "scores.csv") if r["policy"] in ("pair", "pair_full", "full")]
    if len(controls) != len(VIRAL) * len(CASES) * 3:
        raise ValueError("missing original controls")
    for old in controls:
        new = table[old["name"], old["case"], old["policy"]]
        for k in old:
            if old[k] != new[k] and (
                k not in ("rmse_m", "p95_m", "max_step_m", "max_step_deg")
                or not np.isclose(float(old[k]), float(new[k]), atol=1e-7, rtol=0)
            ):
                raise ValueError(f"changed control {old} / {new}")
    print(len(controls), "matching controls")
    for name in ALL_FLIGHTS:
        for case in CASES:
            group = [r for r in events if (r["name"], r["case"]) == (name, case)]
            extra = [r for r in group if int(r["z_peer"]) >= 0 and int(r["xy_peer"]) < 0]
            counts = {"unreliable": 0, "disagreement": 0, "no_peer": 0, "kept": 0}
            seen = {}
            for r in group:
                peer = int(r["checked_peer"])
                if peer >= 0 and (
                    peer not in seen or not seen[peer] or not int(r["accepted"]) or int(r["z_peer"]) < 0
                ):
                    raise ValueError("missing or unverified supporting event")
                seen[int(r["j"])] = int(r["accepted"])
                if int(r["inserted"]) != (int(r["xy_peer"]) >= 0 or peer >= 0):
                    raise ValueError("incorrect insertion")
            for r in extra:
                if not int(r["reliable"]):
                    counts["unreliable"] += 1
                elif not int(r["accepted"]):
                    counts["disagreement"] += 1
                elif int(r["checked_peer"]) < 0:
                    counts["no_peer"] += 1
                else:
                    counts["kept"] += 1
            expected = [len(extra), counts["kept"] + counts["no_peer"], counts["kept"]]
            if expected != [int(table[name, case, p]["extra"]) for p in ("full", "current", "verified")]:
                raise ValueError("insertion totals do not reconcile")
            yield {
                "name": name,
                "case": case,
                "proposals": len(group),
                "original_extra": len(extra),
                **counts,
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=ARCHIVE)
    args = parser.parse_args()
    write(args.folder / "audit.csv", list(audit(args.folder)))
