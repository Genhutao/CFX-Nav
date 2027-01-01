"""Run the independent game SDK benchmark on the current demo occupancy map."""
import argparse
import base64
import os
import subprocess
import tempfile
from pathlib import Path

from audit_web_runtime import ROOT, request, stream, test_server

suffix = ".exe" if os.name == "nt" else ""
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--binary", type=Path, default=ROOT / "build" / ("fluid_serve" + suffix))
parser.add_argument("--jobs", type=Path, default=ROOT.parent / "sdk" / "build" / "shared" / ("bench_jobs" + suffix))
parser.add_argument("--export", type=Path, help="save the binary map for bench_flow or bench_jobs")
parser.add_argument("--export-only", action="store_true", help="skip bench_jobs after exporting")
args = parser.parse_args()
if args.export_only and args.export is None:
    parser.error("--export-only requires --export")

with tempfile.TemporaryDirectory(prefix="cfx-jobs-") as directory:
    path = Path(directory) / "ultra600x.map"
    with test_server(args.binary, True, True) as port:
        request(port, "/api/pause", timeout=20)
        with stream(port) as receive:
            frame = receive(timeout=20)
            w, h = frame["gw"], frame["gh"]
            goal = frame["stats"]["gy"]*w + frame["stats"]["gx"]
            path.write_bytes(f"{w} {h} {goal}\n".encode("ascii") + base64.b64decode(frame["map"], validate=True))
    # The server is gone. Only the binary occupancy grid and goal were
    # imported. The SDK solves its own navigation field with 10/14 costs.
    if args.export is not None:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        with args.export.open("xb") as target:
            target.write(path.read_bytes())
        print(f"Exported {w}x{h} map with goal {goal} to {args.export}", flush=True)
    if not args.export_only:
        subprocess.run([str(args.jobs.resolve(strict=True)), str(path)], check=True)
