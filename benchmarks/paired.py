#!/usr/bin/env python3
"""Profile and compare the full 50-robot simulation command on matched workloads."""

import argparse
import hashlib
import json
import os
import platform
import resource
import subprocess as sp
import time
from pathlib import Path

from verify import verify_run

ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads((ROOT / "configs/experience-bank.json").read_text())


def capture(*args):
    return sp.check_output(args, cwd=ROOT, text=True).strip()


def build(out, ref):
    sha = capture("git", "rev-parse", "--verify", f"{ref}^{{commit}}")
    tree = out / sha
    tree.mkdir()
    sp.run(
        ["tar", "-xC", tree],
        input=sp.check_output(["git", "archive", sha], cwd=ROOT),
        check=True,
    )
    sp.run(
        ["cmake", "-S", tree, "-B", tree / "build", "-DCMAKE_BUILD_TYPE=Release"],
        check=True,
    )
    sp.run(["cmake", "--build", tree / "build", "-j2"], check=True)
    return tree


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def one(tree, name, seed, phase):
    dst = tree / f"{phase}-{name}-{seed}"
    map_path = tree / "maps" / f"{name}.map"
    command = [
        tree / "build/fleet",
        "simulate",
        "--map",
        map_path,
        "--out",
        dst,
        "--seed",
        str(seed),
        "--strategy",
        "congestion",
        "--agents",
        "50",
    ]
    for key, flag in [
        ("ticks", "ticks"),
        ("horizon", "horizon"),
        ("arrival_interval", "arrival-interval"),
        ("max_pending", "max-pending"),
        ("lambda", "lambda"),
        ("max_expansions", "max-expansions"),
        ("deadline_us", "deadline-us"),
        ("congestion_window", "window"),
        ("no_progress_ticks", "no-progress-ticks"),
    ]:
        command += ["--" + flag, str(CONFIG[key])]
    profile = tree / f"{name}.perf"
    if phase == "profile":
        command = [
            "perf",
            "record",
            "-e",
            "cycles:u",
            "-F",
            "999",
            "-o",
            profile,
            "--",
        ] + command
    load = os.getloadavg()
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    start = time.perf_counter_ns()
    with (tree / "stdout.log").open("ab") as log:
        sp.run(command, stdout=log, check=True)
    elapsed = time.perf_counter_ns() - start
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    result = json.loads((dst / "summary.json").read_text())
    check = verify_run(map_path, dst, {**CONFIG, "agents": 50})
    if phase == "profile":
        with (tree / f"{name}.profile").open("w") as report:
            sp.run(
                [
                    "perf",
                    "report",
                    "--stdio",
                    "--no-children",
                    "-i",
                    profile,
                    "--percent-limit",
                    "0.2",
                    "-s",
                    "symbol",
                ],
                stdout=report,
                check=True,
            )
    business = {
        k: v
        for k, v in result.items()
        if not k.startswith(("planning_us", "allocation_us"))
    }
    outputs = [digest(dst / f) for f in ("events.jsonl", "trace.csv")]
    outputs.append(
        hashlib.sha256(json.dumps(business, sort_keys=True).encode()).hexdigest()
    )
    return dict(
        sha=tree.name,
        seed=seed,
        map=name,
        wall_ms=elapsed / 1e6,
        cpu_ms=1000
        * ((after.ru_utime - before.ru_utime) + (after.ru_stime - before.ru_stime)),
        load=load,
        calls=result["planner_calls"],
        completed=result["completed"],
        workload=check["workload_sha256"],
        outputs=outputs,
    )


def compare_faults(trees):
    reference = None
    for tree in trees:
        dst = tree / "fault-check"
        sp.run(
            [
                tree / "build/fleet",
                "simulate",
                "--map",
                tree / "maps/narrow.map",
                "--out",
                dst,
                "--agents",
                "3",
                "--ticks",
                "160",
                "--seed",
                "100",
                "--strategy",
                "congestion",
                "--lambda",
                "2",
                "--max-expansions",
                "2000",
                "--faults",
                tree / "configs/faults.txt",
            ],
            check=True,
            stdout=sp.DEVNULL,
        )
        summary = json.loads((dst / "summary.json").read_text())
        if summary["fault_applied"] != [1, 1] or summary["conflicts"]:
            raise RuntimeError("fault coverage or movement safety failed")
        result = (
            digest(dst / "trace.csv"),
            digest(dst / "events.jsonl"),
            summary["recovery_ticks"],
        )
        if reference is not None and result != reference:
            raise RuntimeError("pause or closure behavior changed")
        reference = result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("revisions", nargs="+")
    p.add_argument(
        "--profile",
        action="store_true",
        help="profile one 50-robot run per map separately",
    )
    p.add_argument(
        "--matrix",
        action="store_true",
        help="also run the 360-case protocol per revision",
    )
    a = p.parse_args()
    root = a.out.resolve()
    root.mkdir()
    trees = [build(root, ref) for ref in a.revisions]
    host = {
        "os": platform.platform(),
        "cpu": next(
            x.split(":", 1)[1].strip()
            for x in Path("/proc/cpuinfo").read_text().splitlines()
            if x.startswith("model name")
        ),
        "affinity": sorted(os.sched_getaffinity(0)),
        "compiler": capture("c++", "--version").splitlines()[0],
        "flags": (trees[0] / "build/CMakeFiles/fleet_core.dir/flags.make")
        .read_text()
        .split("CXX_FLAGS = ")[-1]
        .strip(),
        "config": CONFIG,
        "revisions": [t.name for t in trees],
    }
    (root / "host.json").write_text(json.dumps(host, indent=2) + "\n")
    for t in trees:
        one(t, "open", 1, "warm")
    with (root / "results.jsonl").open("x") as out:
        for seed in [1] if a.profile else CONFIG["seeds"]:
            for name in CONFIG["maps"]:
                runs = []
                for t in trees[:: (1 if seed % 2 else -1)]:
                    r = one(t, name, seed, "profile" if a.profile else "timed")
                    print(json.dumps(r), file=out, flush=True)
                    print(t.name[:7], name, seed, round(r["wall_ms"], 2), flush=True)
                    runs.append(r)
                if any(
                    r["outputs"] != runs[0]["outputs"]
                    or r["workload"] != runs[0]["workload"]
                    for r in runs
                ):
                    raise RuntimeError(
                        "trajectory, events, semantics or workload changed"
                    )
    for t in trees:
        one(t, "cross", 1, "cool")
    if a.matrix:
        compare_faults(trees)
        for t in trees:
            sp.run(
                [
                    "python3",
                    "benchmarks/run.py",
                    "--config",
                    "configs/experience-bank.json",
                    "--out",
                    "matrix",
                    "--binary",
                    "build/fleet",
                    "--workers",
                    "1",
                    "--timeout",
                    "180",
                ],
                cwd=t,
                check=True,
            )
        ref = {}
        for t in trees:
            records = list(
                map(json.loads, (t / "matrix/runs.jsonl").read_text().splitlines())
            )
            if len(records) != 360 or any(r["status"] != "passed" for r in records):
                raise RuntimeError("matrix incomplete")
            for r in records:
                k = r["run_id"]
                sig = [r["artifact_sha256"][x] for x in ("trace.csv", "events.jsonl")]
                if sig != ref.setdefault(k, sig):
                    raise RuntimeError(f"matrix output changed: {k}")
        (root / "matrix-digests.json").write_text(
            json.dumps(ref, sort_keys=True, indent=1) + "\n"
        )


if __name__ == "__main__":
    main()
