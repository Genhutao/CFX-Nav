"""Measure already built binaries sequentially. Store raw per-run quantiles."""
import argparse
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import re
from statistics import median
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "poc_fluid"))
from audit_web_runtime import benchmark_ultra, request, stream, test_server

SUFFIX = ".exe" if os.name == "nt" else ""
BINARY = ROOT / "poc_fluid" / "build" / ("fluid_serve" + SUFFIX)


def loopback(volume, compact):
    capture = io.StringIO()
    with redirect_stdout(capture):
        with test_server(BINARY, True, volume) as port:
            if not request(port, "/api/pause", timeout=30)["paused"]:
                raise RuntimeError("could not pause")
            with stream(port, compact=compact) as receive:
                initial = receive(timeout=30)
                if initial.get("solver") != ("volume" if volume else "fine"):
                    raise RuntimeError("solver mismatch")
                if (initial.get("encoding") == "regions1") != compact:
                    raise RuntimeError("encoding mismatch")
                benchmark_ultra(port, receive)
    return "\n".join(line for line in capture.getvalue().splitlines() if line.startswith("BENCH"))


def run(*args):
    cmd = [str(x) for x in args]
    output = subprocess.check_output(cmd, cwd=ROOT, timeout=420, encoding="utf-8", errors="replace")
    return "\n".join(line for line in output.splitlines() if not line.startswith(("PASS homepage", "CFX-Nav fluid |")))


def parse_run(path):
    """Keep timings from different grid sizes, job counts and solvers distinct."""
    timings, streams = {}, {}
    section = case = ""
    for line in path.read_text(encoding="utf8").splitlines():
        line = line.strip()
        if line.startswith("--- "):
            section, case = line[4:-4], ""
            continue
        if section == "sdk" and line.startswith("Grid "):
            case = line.split(",")[0]
        if section == "solvers":
            if ", build " in line:
                case = line.split(",")[0]
            elif line == "Dense late-state timing":
                case += " late"
        if "loopback SSE:" in line:
            values = re.search(r"([\d.]+) frames/s, ([\d.]+) steps/s, ([\d.]+) MB/s, "
                               r"receive interval P50 ([\d.]+) ms, P95 ([\d.]+) ms", line)
            if not values or section in streams:
                raise ValueError(f"Ambiguous stream result in {path} ({section})")
            streams[section] = tuple(map(float, values.groups()))
            continue
        if section == "actors" and line.count(",") == 9 and not line.startswith("map,"):
            row = line.split(",")
            name, values = f"{row[0]} / {row[8]} actors", row[5:8]
        elif "p50=" in line:
            name = line.split("n=")[0].rstrip()
            values = re.findall(r"p(?:50|95|99)=\s*([\d.]+)", line)
        elif "P50/P95/P99" in line:
            prefix, result = line.split("P50/P95/P99", 1)
            name = " ".join(prefix.split("n=")[0].split())
            values = result.strip().split()[0].split("/")
        else:
            continue
        key = (section, case, name)
        if len(values) != 3 or key in timings:
            raise ValueError(f"Ambiguous timing in {path} ({key})")
        triple = tuple(map(float, values))
        if not (0 <= triple[0] <= triple[1] <= triple[2]):
            raise ValueError(f"Invalid quantiles in {path} ({key})")
        timings[key] = triple
    if set(streams) != {"fine", "volume", "regions1"} or {k[0] for k in timings} != (
            {"sdk", "jobs", "actors", "solvers"} | set(streams)):
        raise ValueError(f"Incomplete measurements in {path}")
    return timings, streams


def summary(folder):
    logs = sorted(path for path in folder.glob("run-*.txt") if re.fullmatch(r"run-\d+\.txt", path.name))
    if not logs:
        raise ValueError(f"No run logs in {folder}")
    timings, streams = zip(*(parse_run(p) for p in logs))
    if any(run.keys() != timings[0].keys() for run in timings[1:]):
        raise ValueError("The runs contain different benchmark cases")

    def row(key, runs):
        return " | ".join(f"{median(group):.3f}" for group in zip(*(r[key] for r in runs)))

    lines = [f"# CPU results for {len(logs)} runs", "",
             "Each column reports the median of that metric across runs. Times are in microseconds.",
             "For x128 tests each observation is the average time per call in a group of 128.", "",
             "| Group | Case | Operation | P50 | P95 | P99 |",
             "| --- | --- | --- | ---: | ---: | ---: |"]
    for key in sorted(timings[0]):
        lines.append("| " + " | ".join(key) + " | " + row(key, timings) + " |")
    lines += ["", "## Loopback SSE", "",
              "| Format | Frames/s | Steps/s | MB/s | P50 interval (ms) | P95 interval (ms) |",
              "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for name in ("fine", "volume", "regions1"):
        lines.append(f"| {name} | " + row(name, streams) + " |")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--out", type=Path, help="measure into a new output directory")
    target.add_argument("--summarize", type=Path, help="print a summary of existing run-N.txt logs")
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--threads", type=int, default=6,
                        help="OpenMP worker limit for solvers (the game benchmark always tests 1 and 6 workers)")
    args = parser.parse_args()
    if args.summarize:
        print(summary(args.summarize), end="")
        return
    if args.runs < 1 or args.threads < 1:
        parser.error("positive runs and threads required")
    args.out.mkdir(parents=True, exist_ok=False)
    os.environ["OMP_NUM_THREADS"] = str(args.threads)
    os.environ["OMP_WAIT_POLICY"] = "PASSIVE"
    os.environ["GOMP_SPINCOUNT"] = "0"
    tests = [
        ("sdk", lambda: run(ROOT / "sdk" / "build" / "shared" / ("bench_nav" + SUFFIX))),
        ("jobs", lambda: run(sys.executable, "-B", ROOT / "poc_fluid" / "audit_game_jobs.py")),
        ("actors", lambda: run(ROOT / "pathfinder" / "native" / "build" / ("audit_agents" + SUFFIX))),
        ("solvers", lambda: run(ROOT / "poc_fluid" / "build" / ("audit_volume" + SUFFIX), "poc_fluid/reference")),
    ]
    streams = [("fine", False, False), ("volume", True, False), ("regions1", True, True)]
    for i in range(args.runs):
        log = args.out / f"run-{i+1}.txt"
        with log.open("x", encoding="utf8", newline="\n") as out:
            def record(label, measure):
                print(f"run {i+1}/{args.runs} {label}", flush=True)
                print(f"--- {label} ---", file=out)
                print(measure(), file=out, flush=True)
            for label, measure in tests:
                record(label, measure)
            # Rotate mode order between runs. Every stream uses a fresh server.
            k = i % len(streams)
            for label, use_volume, packed in streams[k:] + streams[:k]:
                record(label, lambda: loopback(use_volume, packed))
        print("PASS", log, flush=True)
    destination = args.out / "summary.md"
    destination.write_text(summary(args.out), encoding="utf8")
    print("PASS", destination, flush=True)


if __name__ == "__main__":
    main()
