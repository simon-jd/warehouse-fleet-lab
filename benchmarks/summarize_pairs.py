"""Summarize matched, unprofiled simulator processes and all their planning calls."""

import json
import math
import statistics as st
import sys
from pathlib import Path


def quantiles(xs):
    xs = sorted(xs)
    return [
        round(xs[math.ceil(len(xs) * p / 1000) - 1], 3) for p in (500, 950, 990, 999)
    ]


def summarize(root):
    rows = list(map(json.loads, (root / "results.jsonl").read_text().splitlines()))
    refs = json.loads((root / "host.json").read_text())["revisions"]
    by_rev = {}
    matched = {}
    for sha in refs:
        data = {}
        calls = []
        for r in rows:
            if r["sha"] != sha:
                continue
            name, seed = r["map"], r["seed"]
            evidence = (r["workload"], r["outputs"])
            if matched.setdefault((name, seed), evidence) != evidence:
                raise ValueError("different workload or simulated outputs")
            if (name, seed) in data:
                raise ValueError("duplicate run")
            data[name, seed] = r["wall_ms"]
            summary = root / sha / f"timed-{name}-{seed}" / "summary.json"
            calls.extend(json.loads(summary.read_text())["planning_us"])
        if len(data) != 30:
            raise ValueError("expected 30 timed trials")
        by_rev[sha] = data
        elapsed = sum(data.values()) / 1000
        cpu = [r["cpu_ms"] for r in rows if r["sha"] == sha]
        loads = [r["load"][0] for r in rows if r["sha"] == sha]
        print(
            sha,
            "wall_ms",
            quantiles(data.values()),
            "cpu_ms",
            quantiles(cpu),
            "calls",
            len(calls),
            "planning_us",
            quantiles(calls),
            "ticks/s",
            round(9000 / elapsed, 2),
            "calls/s",
            round(len(calls) / elapsed, 2),
            "cpu_s",
            round(sum(cpu) / 1000, 3),
            "load",
            min(loads),
            max(loads),
        )
        for m in sorted(set(k[0] for k in data)):
            print(m, quantiles(v for k, v in data.items() if k[0] == m))
    for first, last in list(zip(refs, refs[1:])) + (
        [(refs[0], refs[-1])] if len(refs) > 2 else []
    ):
        if first == last:
            continue
        a, b = by_rev[first], by_rev[last]
        deltas = [(1 - b[k] / a[k]) * 100 for k in a]
        wins = sum(d > 0 for d in deltas)
        n = sum(d != 0 for d in deltas)
        p = min(
            1, 2 * sum(math.comb(n, i) for i in range(min(wins, n - wins) + 1)) / 2**n
        )
        print(
            first[:7],
            last[:7],
            "median wall time savings %",
            round(st.median(deltas), 2),
            "SD",
            round(st.stdev(deltas), 2),
            "wins",
            wins,
            "two-sided sign p",
            p,
        )


if __name__ == "__main__":
    summarize(Path(sys.argv[1]))
