#!/usr/bin/env python3
"""Regression oracle for the RRT scenarios.

Every scenario is deterministic: main() never seeds rand(), so a given build produces the same
tree every run.  That makes "goal cost and node count are unchanged" a usable correctness check
for any refactor that is supposed to preserve behaviour.

    tools/regression.py baseline            # record the current build as the reference
    tools/regression.py check               # compare the current build against it
    tools/regression.py check --quick       # 2D scenarios only (seconds, not minutes)
    tools/regression.py check --only 3d,racer
    tools/regression.py baseline --skip racer

Scenarios run in a scratch directory with maps/ symlinked in, so repository output/ is never
touched.  Cost and node count must match exactly; elapsed time is recorded for information only
and never fails a check.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASELINE = os.path.join(REPO, "tools", "regression_baseline.json")

# Ordered fastest first so a failure usually surfaces early.
# racer_short is the only racer entry that proves anything: plain racer never reaches its goal
# at its default sample count, so its cost and node count would match almost any behaviour.
SCENARIOS = ["2d_field", "2d_walls", "2d_elevation", "racer_short", "floater", "racer", "3d"]
QUICK = ["2d_walls", "2d_field", "2d_elevation"]

RESULT_RE = re.compile(r"Final path cost:\s*([-\w.]+),\s*nodes:\s*(\d+)")


def find_binary(explicit):
    # Absolute, because scenarios run from a scratch directory where a relative path would not
    # resolve.
    if explicit:
        if not os.path.isfile(explicit):
            sys.exit(f"no such binary: {explicit}")
        return os.path.abspath(explicit)
    candidates = [
        os.path.join(REPO, "build", "main"),
        os.path.join(REPO, "cmake-build-debug", "main"),
        os.path.join(REPO, "cmake-build-release", "main"),
    ]
    found = [os.path.abspath(c) for c in candidates if os.path.isfile(c)]
    if not found:
        sys.exit(
            "could not find a 'main' binary; pass --binary PATH.\n"
            "Looked in: " + ", ".join(candidates)
        )
    return found[0]


def run_scenario(binary, scenario, workdir, timeout):
    """Returns (cost, nodes, seconds) with cost as a string so inf and nan compare exactly."""
    started = time.monotonic()
    try:
        proc = subprocess.run(
            [binary, scenario],
            cwd=workdir,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
    except subprocess.TimeoutExpired:
        return None, None, time.monotonic() - started
    elapsed = time.monotonic() - started
    match = RESULT_RE.search(proc.stdout)
    if not match:
        sys.stderr.write(
            f"  {scenario}: no result line in output (exit {proc.returncode})\n"
            f"  last stderr: {proc.stderr.strip()[-300:]}\n"
        )
        return None, None, elapsed
    return match.group(1), int(match.group(2)), elapsed


def select(args):
    if args.only:
        names = [s.strip() for s in args.only.split(",") if s.strip()]
        unknown = [n for n in names if n not in SCENARIOS]
        if unknown:
            sys.exit(f"unknown scenario(s): {', '.join(unknown)}")
        return names
    names = QUICK if args.quick else list(SCENARIOS)
    if args.skip:
        skipped = {s.strip() for s in args.skip.split(",")}
        names = [n for n in names if n not in skipped]
    return names


def collect(args, names):
    binary = find_binary(args.binary)
    print(f"binary: {binary}")
    workdir = tempfile.mkdtemp(prefix="rrt-regression-")
    os.symlink(os.path.join(REPO, "maps"), os.path.join(workdir, "maps"))
    results = {}
    try:
        for name in names:
            print(f"  running {name} ...", end="", flush=True)
            cost, nodes, elapsed = run_scenario(binary, name, workdir, args.timeout)
            if cost is None:
                print(f" FAILED TO RUN after {elapsed:.1f}s")
                results[name] = None
            else:
                print(f" cost={cost} nodes={nodes} ({elapsed:.1f}s)")
                results[name] = {"cost": cost, "nodes": nodes, "seconds": round(elapsed, 1)}
    finally:
        shutil.rmtree(workdir, ignore_errors=True)
    return results


def cmd_baseline(args):
    names = select(args)
    results = collect(args, names)
    if any(v is None for v in results.values()):
        sys.exit("refusing to record a baseline containing a scenario that failed to run")
    existing = {}
    if os.path.isfile(BASELINE):
        with open(BASELINE) as handle:
            existing = json.load(handle).get("scenarios", {})
    existing.update(results)
    with open(BASELINE, "w") as handle:
        json.dump({"scenarios": existing}, handle, indent=2, sort_keys=True)
        handle.write("\n")
    print(f"\nwrote {BASELINE} ({len(existing)} scenarios recorded)")
    return 0


def cmd_check(args):
    if not os.path.isfile(BASELINE):
        sys.exit(f"no baseline at {BASELINE}; run 'tools/regression.py baseline' first")
    with open(BASELINE) as handle:
        base = json.load(handle)["scenarios"]

    names = select(args)
    missing = [n for n in names if n not in base]
    if missing:
        print(f"note: no baseline for {', '.join(missing)}; they will be reported as NEW")
    results = collect(args, names)

    print()
    print(f"{'scenario':<14}{'cost':>12}{'nodes':>9}{'baseline cost':>16}{'nodes':>9}   verdict")
    failures = 0
    for name in names:
        now = results[name]
        ref = base.get(name)
        if now is None:
            verdict, failures = "DID NOT RUN", failures + 1
            print(f"{name:<14}{'-':>12}{'-':>9}"
                  f"{(ref['cost'] if ref else '-'):>16}{(ref['nodes'] if ref else '-'):>9}   {verdict}")
            continue
        if ref is None:
            verdict = "NEW"
        elif now["cost"] == ref["cost"] and now["nodes"] == ref["nodes"]:
            verdict = "match"
        else:
            verdict = "CHANGED"
            failures += 1
        print(f"{name:<14}{now['cost']:>12}{now['nodes']:>9}"
              f"{(ref['cost'] if ref else '-'):>16}{(ref['nodes'] if ref else '-'):>9}   {verdict}")

    print()
    if failures:
        print(f"FAIL: {failures} scenario(s) differ from the baseline.")
        print("If the change was intended, re-record with 'tools/regression.py baseline'.")
    else:
        print(f"PASS: {len(names)} scenario(s) match the baseline.")
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                    formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["baseline", "check"])
    parser.add_argument("--binary", help="path to the 'main' executable")
    parser.add_argument("--quick", action="store_true", help="2D scenarios only")
    parser.add_argument("--only", help="comma-separated scenario list")
    parser.add_argument("--skip", help="comma-separated scenarios to leave out")
    parser.add_argument("--timeout", type=int, default=2400, help="per-scenario timeout, seconds")
    args = parser.parse_args()
    return cmd_baseline(args) if args.command == "baseline" else cmd_check(args)


if __name__ == "__main__":
    sys.exit(main())
