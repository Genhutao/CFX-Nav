"""Compile identical benchmark drivers for two local source trees and compare them.

Use a local checkout of e808733 as --baseline and an audit_game_jobs.py
--export file as --map. No downloads, services, or GPU are used here.
The native simulation audit requires an x86-64-v3 machine and OpenMP.
"""
import argparse
import csv
import hashlib
import io
import os
from pathlib import Path
import re
from statistics import median
import subprocess

ROOT = Path(__file__).resolve().parents[1]
EXE = ".exe" if os.name == "nt" else ""
METRICS = ("p50_us", "p95_us", "p99_us")


def build(cxx, src, out):
    out.mkdir(parents=True, exist_ok=True)
    common = [cxx, "-std=c++17", "-O3", "-DNDEBUG"]
    if os.name == "nt":
        common.append("-static")
    sdk = src / "sdk"
    inc = "-I" + str(sdk / "include")
    obj = out / "nav.o"
    subprocess.run([*common, inc, "-c", sdk / "src/cfx_nav.cpp", "-o", obj], check=True)
    for target in ("bench_flow", "bench_jobs"):
        subprocess.run([*common, "-pthread", inc, ROOT / f"sdk/tests/{target}.cpp",
                        obj, "-o", out / (target + EXE)], check=True)
    native = src / "pathfinder/native"
    subprocess.run([*common, "-march=x86-64-v3", "-fopenmp", "-I" + str(native),
                    ROOT / "pathfinder/native/tests/audit_flow.cpp",
                    native / "cfx_extents.cpp", "-o", out / ("audit_flow" + EXE)], check=True)


def execute(binary, *args):
    env = dict(os.environ, OMP_NUM_THREADS="6", OMP_WAIT_POLICY="PASSIVE", GOMP_SPINCOUNT="0")
    run = subprocess.run([binary, *args], env=env, capture_output=True, encoding="utf8", timeout=900)
    if run.returncode:
        raise RuntimeError(f"{binary.name} failed ({run.returncode})\n{run.stdout[-1000:]}\n{run.stderr[-1000:]}")
    return run.stdout, run.stderr


def measure(folder, args, streaming=False):
    results, checks, memory = {}, [], {}

    def add(key, n, values):
        p50, p95, p99 = map(float, values)
        if key in results or not (int(n) and 0 <= p50 <= p95 <= p99):
            raise ValueError(f"Invalid timing for {key}")
        results[key] = (int(n), p50, p95, p99)

    flags = ["--full", "--map", args.map, "--samples", str(args.samples)]
    if streaming:
        flags.append("--stream")
    text, stderr = execute(folder / ("bench_flow" + EXE), *flags)
    checks.extend(stderr.splitlines())
    for row in csv.DictReader(io.StringIO(text)):
        key = ("stream" if streaming else "sdk", row["map"], row["operation"], int(row["agents"]))
        add(key, row["n"], (row[name] for name in METRICS))
    if streaming:
        if len(results) != 30:
            raise ValueError("Incomplete streamed timing data")
        return results

    text, _ = execute(folder / ("bench_jobs" + EXE), "--layouts", args.map)
    layout = None
    for line in text.splitlines():
        if line.startswith("layout "):
            layout = line.split()[1]
        m = re.fullmatch(r"\s*(.*?)\s+workers=(\d+) n=(\d+)\s+P50/P95/P99 ([\d./]+) us", line)
        if m:
            name, threads, n, us = m.groups()
            add(("jobs", layout, name + "-t" + threads, 1000000), n, us.split("/"))
    if sum(k[0] == "jobs" for k in results) != 24:
        raise ValueError("Incomplete job layout timings")

    text, _ = execute(folder / ("audit_flow" + EXE), "--ultra")
    for line in text.splitlines():
        if line.startswith("PASS"):
            checks.append(line)
        elif " field_bytes=" in line:
            checks.append(line.split(" field_bytes=")[0])
            case = line.split()[0]
            memory[case] = int(line.split(" field_bytes=")[1].split()[0])
            agents = int(line.split(" actors=")[1].split()[0])
        elif line and not line.startswith("map,"):
            name, op, n, *times = line.split(",")
            if name != case:
                raise ValueError("Unmatched map")
            add(("native", name, op, agents), n, times)
    if len(memory) != 8 or len(checks) != 17 or len(results) != 117:
        # Six field hashes + two densities + one topology test + eight traces.
        raise ValueError(f"Incomplete comparison: {len(memory)} maps, {len(checks)} checks, {len(results)} timings")
    return results, checks, memory


def save(path, header, rows):
    with path.open("w", newline="", encoding="utf8") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(header)
        writer.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--baseline", type=Path, required=True)
    p.add_argument("--map", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--cxx", default="g++")
    p.add_argument("--samples", type=int, default=24)
    p.add_argument("--rounds", type=int, default=3)
    p.add_argument("--reuse", action="store_true", help="reuse previously compiled local binaries")
    args = p.parse_args()
    if not 1 <= args.samples <= 256 or not 1 <= args.rounds <= 100:
        p.error("invalid samples or rounds")
    dest = args.out.resolve()
    folders = {k: dest / "bin" / k for k in ("before", "after")}
    if not args.reuse:
        for k, src in (("before", args.baseline), ("after", ROOT)):
            print("Compiling", k, flush=True)
            build(args.cxx, src.resolve(strict=True), folders[k])
    raw, memory, checks = [], {}, None
    for r in range(args.rounds):
        for k in list(folders)[::1 if r % 2 == 0 else -1]:
            print(f"Round {r+1} {k}", flush=True)
            result, audit, sizes = measure(folders[k], args)
            if checks is None:
                checks = audit
            if audit != checks:
                raise ValueError(f"Different fields, densities or traces in round {r+1} {k}\n{audit}\n{checks}")
            if memory.setdefault(k, sizes) != sizes:
                raise ValueError("Unstable field sizes")
            raw.append((r+1, k, result))
        print("Checking the first build in slices", flush=True)
        raw.append((r+1, "stream", measure(folders["after"], args, streaming=True)))
        for kind in ("before", "after", "stream"):
            last = next(m for _, v, m in reversed(raw) if v == kind)
            if any(m.keys() != last.keys() for _, v, m in raw if v == kind):
                raise ValueError("Different cases between rounds")
        if raw[0][2].keys() != raw[1][2].keys():
            raise ValueError("Different cases between revisions")
        labels = ("suite", "scene", "operation", "agents")
        save(dest / "rounds.csv", ("round", "version", *labels, "n", *METRICS),
             ((i, k, *key, *val) for i, k, m in raw for key, val in m.items()))
        rows = []
        for k in folders.keys() | {"stream"}:
            trials = [m for _, v, m in raw if v == k]
            for key in trials[0]:
                values = [median(m[key][i] for m in trials) for i in (1, 2, 3)]
                rows.append((*key, k, *values))
        save(dest / "medians.csv", (*labels, "version", *METRICS), sorted(rows))
        save(dest / "memory.csv", ("scene", "before_field_bytes", "after_field_bytes"),
             ((name, size, memory["after"][name]) for name, size in memory["before"].items()))
        digest = hashlib.sha256(args.map.read_bytes()).hexdigest()
        (dest / "checks.txt").write_text(
            f"map SHA256 {digest}\n" + "\n".join(checks) + "\n", encoding="utf8", newline="\n")
    print("Comparing flow and closed modes", flush=True)
    modes, _ = execute(folders["after"] / ("audit_flow" + EXE), "--modes")
    if len(modes.splitlines()) != 14:
        raise ValueError("Incomplete native mode comparison")
    (dest / "modes.csv").write_text(modes.split("\n", 1)[1], encoding="utf8", newline="\n")
    print("PASS matching fields, densities, trajectories and job results", flush=True)


if __name__ == "__main__":
    main()
