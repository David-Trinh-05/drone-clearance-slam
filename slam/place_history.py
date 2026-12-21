"""Exploratory causal consistency after observing the fixed cutoff's false positives."""

from slam.place_study import error_deg


def prior_support(current, previous):
    """Require a distinct, nearby historical winner with similar orientation."""
    return 1 <= abs(current[0] - previous[0]) <= 3 and error_deg(current[1], previous[1]) <= 18


def history(records):
    accepted = {}
    for row in records:
        if row["method"] != "context" or row["accepted"] != "1":
            continue
        route, j = row["route"], int(row["query"])
        current = (int(row["best"]), float(row["yaw_deg"]))
        support = [
            j - d
            for d in (1, 2)
            if (route, j - d) in accepted and prior_support(current, accepted[route, j - d])
        ]
        accepted[route, j] = current
        yield {
            "route": route,
            "query": j,
            "best": current[0],
            "support": " ".join(map(str, support)),
            "keep": int(bool(support)),
            "place_correct": int(row["first_hit"] == "1"),
        }
