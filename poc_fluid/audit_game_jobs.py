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
args = parser.parse_args()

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
    subprocess.run([str(args.jobs.resolve(strict=True)), str(path)], check=True)
