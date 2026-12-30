"""Black-box HTTP/SSE regression checks. Only the subprocess started here is tested.

    python poc_fluid/audit_web_runtime.py --binary poc_fluid/build/fluid_serve.exe
    python3 poc_fluid/audit_web_runtime.py --binary poc_fluid/fluid_serve --ultra
    python3 poc_fluid/audit_web_runtime.py --binary poc_fluid/fluid_serve --benchmark
"""

import argparse
import base64
import http.client
import json
import math
import os
import socket
import struct
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path


ROOT = Path(__file__).resolve().parent
HOST = "127.0.0.1"


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def request(port, path, status=200, timeout=4):
    conn = http.client.HTTPConnection(HOST, port, timeout=timeout)
    try:
        home = path == "/"
        conn.request("GET" if home else "POST", path)
        with conn.getresponse() as response:
            body = response.read()
            mime = "text/html" if home else "application/json"
            check(response.status == status, f"{path}: HTTP {response.status}, {body[:160]!r}")
            check(response.headers.get_content_type() == mime, f"{path}: expected {mime}")
            check(response.getheader("Content-Length") == str(len(body)), f"{path}: bad length")
            if home:
                check(b"<html" in body.lower(), "homepage missing HTML")
                return
            data = json.loads(body)
            check(data["ok"] is (status == 200), f"{path}: {data}")
            return data
    finally:
        conn.close()


@contextmanager
def test_server(binary, ultra, volume=False):
    with socket.socket() as probe:
        probe.bind((HOST, 0))
        port = probe.getsockname()[1]
    args = [str(binary.resolve(strict=True)), str(port)]
    if not ultra:
        args.append("rooms2k")
    elif volume:
        args.extend(("ultra600x", "volume"))
    env = os.environ.copy()
    env.setdefault("OMP_NUM_THREADS", "4")
    # Launch outside poc_fluid to exercise UI path resolution. Keep default SIGPIPE.
    process = subprocess.Popen(args, cwd=ROOT.parent, env=env)
    try:
        deadline = time.monotonic() + (90 if ultra else 15)
        while True:
            check(process.poll() is None, f"server exited during startup ({process.returncode})")
            remaining = deadline - time.monotonic()
            check(remaining > 0, "server did not start")
            try:
                request(port, "/", timeout=remaining)
                break
            except ConnectionRefusedError:
                time.sleep(0.04)
        check(process.poll() is None, "server failed to bind its test port")
        print(f"PASS homepage on port {port} (pid {process.pid})", flush=True)
        yield port
        check(process.poll() is None, f"server exited early ({process.returncode})")
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


@contextmanager
def stream(port, *, slow=False, reset=False, compact=False):
    with socket.socket() as sock:
        if slow:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
        sock.settimeout(5)
        sock.connect((HOST, port))
        route = b"/stream?format=regions1" if compact else b"/stream"
        sock.sendall(b"GET " + route + b" HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n")
        with http.client.HTTPResponse(sock) as response:
            response.begin()
            check(response.status == 200 and response.headers.get_content_type() == "text/event-stream",
                  "expected SSE response")

            def receive(predicate=lambda frame: True, timeout=5, *, raw=False):
                deadline = time.monotonic() + timeout
                while True:
                    remaining = deadline - time.monotonic()
                    check(remaining > 0, "expected SSE state did not arrive")
                    sock.settimeout(remaining)
                    line = response.readline()
                    check(line, "SSE disconnected unexpectedly")
                    if line.startswith(b"data:"):
                        if raw:
                            return line
                        frame = json.loads(line[5:])
                        if predicate(frame):
                            return frame

            yield receive
            if reset:
                # Force RST rather than an orderly EOF on the test connection.
                fmt = "HH" if os.name == "nt" else "ii"
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack(fmt, 1, 0))


def validate(frame, scenario, spawned, bitmap=None):
    """Check wire lengths, accounting, and all displayed coordinates against the map."""
    width, height, stats = frame["gw"], frame["gh"], frame["stats"]
    check(frame["mapVer"] > 0 and isinstance(frame["paused"], bool), "bad map version or pause")
    check(frame["speed"] > 0 and 0 <= frame["simFps"] < math.inf, "bad speed or simFps")
    check(stats["scenario"] == scenario and stats["spawned"] == spawned, f"wrong scenario/total: {stats}")
    mass, arrived = stats["mass"], stats["arrivedMass"]
    check(mass >= 0 and arrived >= 0 and math.isclose(mass + arrived, spawned, rel_tol=1e-5, abs_tol=0.01),
          f"mass not conserved: {stats}")
    check(abs(stats["alive"] - mass) < 1 and abs(stats["arrived"] - arrived) < 1,
          f"bad rounded counts: {stats}")
    csr = 100 * arrived / spawned if spawned else 0
    check(abs(stats["csr"] - csr) <= 0.1, f"bad arrival percentage: {stats}")
    if bitmap is None:
        bitmap = base64.b64decode(frame["map"], validate=True)
    check(len(bitmap) == width * height, "wrong map length")
    gx, gy = stats["gx"], stats["gy"]
    check(0 <= gx < width and 0 <= gy < height and not bitmap[gy * width + gx], "goal blocked or outside map")
    pos = base64.b64decode(frame["pos"], validate=True)
    states = base64.b64decode(frame["st"], validate=True)
    check(len(pos) == 8 * len(states), "position/status count mismatch")
    check(len(states) == min(stats["alive"], 130000), "wrong number of materialized points")
    quadrants = set()
    for x, y in struct.iter_unpack("<ff", pos):
        if not (0 <= x < width and 0 <= y < height) or bitmap[int(y) * width + int(x)]:
            raise AssertionError(f"point outside open map at {(x, y)}")
        if scenario == "ultra600x":
            quadrants.add((x >= width / 2, y >= height / 2))
    if scenario == "ultra600x" and spawned == 1_000_000:
        check(len(quadrants) == 4, "ultra preview missing a quadrant (row-prefix truncation?)")
    return bitmap


def measure_speed(port, receive, speed):
    request(port, f"/api/speed?x={speed}")
    first = receive(lambda f: not f["paused"] and f["speed"] == speed)
    start = time.perf_counter()
    while True:
        frame = receive()
        elapsed = time.perf_counter() - start
        if elapsed >= 0.8:
            return (frame["t"] - first["t"]) / elapsed


def benchmark_ultra(port, receive):
    """Measure loopback SSE and read just the timing metadata, without decoding the points."""
    check(not request(port, "/api/pause")["paused"], "could not resume ultra")
    receive(lambda f: not f["paused"])
    warmup = time.perf_counter()
    while time.perf_counter() - warmup < 0.5:
        receive(raw=True)

    first = receive(raw=True)
    intervals = []
    cpu_us = []
    byte_count = 0
    start = previous = time.perf_counter()
    while previous - start < 3:
        last = receive(raw=True)
        now = time.perf_counter()
        intervals.append((now - previous) * 1000)
        byte_count += len(last)
        previous = now
        header = json.loads(last[5:last.index(b',"pos":')] + b'}')
        suffix = last.rsplit(b'"packetMs":', 1)[1]
        packet = float(suffix.split(b'}', 1)[0])
        check(packet >= header["previewMs"] >= 0, "inconsistent packet timing")
        cpu_us.append(tuple(1000*v for v in (
            header["stepMs"], header["previewMs"], packet - header["previewMs"], header["stepMs"] + packet)))
    elapsed = previous - start
    check(request(port, "/api/pause")["paused"], "could not pause ultra")
    ticks = json.loads(last[5:])["t"] - json.loads(first[5:])["t"]
    check(ticks > 0, "ultra ticks did not advance")
    intervals.sort()
    n = len(intervals)
    for label, data in zip(("tick", "sample", "encode + metadata", "tick + packet"), zip(*cpu_us)):
        ordered = sorted(data)
        quantiles = [ordered[math.ceil(n*p/100)-1] for p in (50, 95, 99)]
        print(f"BENCH server {header['solver']} {label} P50/P95/P99 "
              + "/".join(f"{v:.1f}" for v in quantiles) + " us")
    print(f"BENCH ultra600x loopback SSE: {n} frames in {elapsed:.3f}s, "
          f"{n / elapsed:.2f} frames/s, {ticks / elapsed:.2f} steps/s, "
          f"{byte_count / elapsed / 1e6:.2f} MB/s, receive interval "
          f"P50 {intervals[math.ceil(n * 0.50) - 1]:.2f} ms, "
          f"P95 {intervals[math.ceil(n * 0.95) - 1]:.2f} ms", flush=True)


def volume_edits(port, receive, frame):
    """The live volume solver must also survive clear, inject, wall changes and scenario switches."""
    check(frame["regionCount"] > 0 and frame["volumeSide"] == 32, "expected large connected volumes")
    for name, total in (("ultra600x", 1_000_000), ("mega30x", 50_000)):
        if name == "mega30x":
            request(port, "/api/scenario?name=mega30x", timeout=30)
            frame = receive(lambda f: f["stats"]["scenario"] == name, timeout=30)
            check(frame["solver"] == "volume" and frame["volumeSide"] == 12, "wrong mega solver")
            validate(frame, name, total)
        # Avoid the goal. Select an actual occupied cell from the current frame.
        gx, gy = frame["stats"]["gx"], frame["stats"]["gy"]
        x, y = next((int(x), int(y)) for x,y in struct.iter_unpack("<ff", base64.b64decode(frame["pos"]))
                    if (int(x)-gx)**2 + (int(y)-gy)**2 > 16)
        for blocked in (1, 0):
            version = frame["mapVer"]
            request(port, f"/api/wall?x={x}&y={y}&r=1&b={blocked}", timeout=30)
            frame = receive(lambda f: f["mapVer"] > version, timeout=30)
            bitmap = validate(frame, name, total)
            check(bitmap[y*frame["gw"]+x] == blocked, "volume map edit was lost")
        request(port, "/api/clear")
        empty = receive(lambda f: f["stats"]["spawned"] == 0)
        validate(empty, name, 0, bitmap)
        request(port, f"/api/inject?n={total}")
        refilled = receive(lambda f: f["stats"]["spawned"] == total)
        validate(refilled, name, total, bitmap)
        print(f"PASS volume {name} occupied brush, erase, clear, inject", flush=True)


def audit(port, ultra, benchmark=False, volume=False):
    check(request(port, "/api/pause", timeout=15)["paused"], "startup should be running")
    if ultra:
        with stream(port) as receive:
            frame = receive(timeout=20)
            validate(frame, "ultra600x", 1_000_000)
            check(frame["solver"] == ("volume" if volume else "fine"), "wrong selected solver")
            check((frame["gw"], frame["gh"]) == (2560, 1440), "wrong ultra dimensions")
            print("PASS default ultra600x snapshot", flush=True)
            if benchmark:
                benchmark_ultra(port, receive)
                frame = receive(lambda f: f["paused"])
            if volume:
                volume_edits(port, receive, frame)
        request(port, "/api/scenario?name=rooms2k")

    with stream(port) as receive:
        first = receive()
        rooms = validate(first, "rooms2k", 2000)
        check(first["solver"] == "fine", "small scenarios require the calibrated solver")
        check(first["paused"], "pause not reflected in first frame")
        with stream(port, reset=True) as peer:
            second = peer()
            check(validate(second, "rooms2k", 2000) == rooms, "second client's map differs")
            check(second["t"] == first["t"] and second["mapVer"] == first["mapVer"],
                  "initial clients disagree on tick or map version")
            # A timed-out HTTPResponse cannot be reused, so test silence on this peer.
            try:
                peer(timeout=0.25)
            except socket.timeout:
                pass
            else:
                raise AssertionError("repeated idle frame while paused")
        with stream(port) as peer:
            reconnected = peer()
            check(validate(reconnected, "rooms2k", 2000) == rooms, "reconnect lost map")
            check(reconnected["mapVer"] == first["mapVer"], "wrong map version on reconnect")
            request(port, "/api/scenario?name=open2k")

            def changed(f):
                return f["mapVer"] > first["mapVer"]

            opened, other = receive(changed), peer(changed)
            bitmap = validate(opened, "open2k", 2000)
            check(bitmap != rooms and validate(other, "open2k", 2000) == bitmap, "map switch mismatch")
            check(opened["mapVer"] == other["mapVer"], "clients disagree on new map version")
        print("PASS paused idle, reconnect, reset and two-client map switch", flush=True)

        goal = opened["stats"]
        for path in ("/api/mode?m=classic", "/api/scenario?name=oppose2k", "/api/scenario?name=cross2k",
                     "/api/scenario?name=unknown", "/api/inject?n=nan", "/api/inject?n=-1",
                     "/api/inject?n=123abc", "/api/speed?x=inf", "/api/speed?x=0",
                     "/api/wall?x=1&y=1&b=1&r=2147483647", "/api/wall?x=-1&y=1&b=0",
                     f"/api/wall?x={goal['gx']}&y={goal['gy']}&r=1&b=1"):
            request(port, path, 400)
        request(port, "/api/unknown", 404)
        request(port, "/api/pause")
        normal = measure_speed(port, receive, 1)
        quarter = measure_speed(port, receive, 0.25)
        print(f"Tick rates: 1x {normal:.1f}/s, 0.25x {quarter:.1f}/s", flush=True)
        check(normal > 0 and 0.12 < quarter / normal < 0.45, "quarter speed does not scale ticks")
        request(port, "/api/pause")
        paused = receive(lambda f: f["paused"])
        validate(paused, "open2k", 2000, bitmap)
        check(paused["mapVer"] == opened["mapVer"], "rejected commands changed map")
        request(port, "/api/clear")
        cleared = receive(lambda f: f["stats"]["spawned"] == 0)
        validate(cleared, "open2k", 0, bitmap)
        check(cleared["paused"] and cleared["pos"] == cleared["st"] == "", "clear left points")
        print("PASS unsupported modes, speed and paused clear", flush=True)

        request(port, "/api/inject?n=50000")
        injected = receive(lambda f: f["stats"]["spawned"] == 50000)
        validate(injected, "open2k", 50000, bitmap)
        # Draw across a known populated cell so conservation also tests mass relocation.
        points = struct.iter_unpack("<ff", base64.b64decode(injected["pos"]))
        x, y = next((int(x), int(y)) for x, y in points if 20 < x < 40 and 15 < y < 35)
        request(port, f"/api/wall?x={x}&y={y}&b=1&r=1")
        wall = receive(lambda f: f["mapVer"] > injected["mapVer"])
        bitmap = validate(wall, "open2k", 50000)
        check(bitmap[y * wall["gw"] + x] == 1, "new wall missing")
        check(wall["paused"] and wall["t"] == cleared["t"], "paused edits advanced simulation")

        # Never read the second client's body. Several MB must reach the healthy
        # client while the API remains responsive and the new wall stays empty.
        with stream(port, slow=True, reset=True):
            request(port, "/api/speed?x=1")
            request(port, "/api/pause")
            running = receive(lambda f: f["t"] >= wall["t"] + 16)
            validate(running, "open2k", 50000, bitmap)
            check(request(port, "/api/pause")["paused"], "API unresponsive with stalled peer")
        validate(receive(lambda f: f["paused"]), "open2k", 50000, bitmap)
        print("PASS injection, wall occupancy, mass conservation and stalled peer", flush=True)

        request(port, "/api/pause")
        receive(lambda f: not f["paused"])
        request(port, "/api/clear")
        empty = receive(lambda f: f["stats"]["spawned"] == 0)
        validate(empty, "open2k", 0, bitmap)
        check(empty["simFps"] == empty["stepMs"] == 0, "empty scene retained stale rates")
        time.sleep(.2)
        with stream(port) as peer:
            fresh = peer()
            check(fresh["t"] == empty["t"], "empty scene advanced")
            validate(fresh, "open2k", 0)
        request(port, "/api/inject?n=1")
        validate(receive(lambda f: f["t"] > empty["t"]), "open2k", 1, bitmap)
        print("PASS live clear, empty reconnect and single-unit reinjection", flush=True)


def main():
    name = "fluid_serve.exe" if os.name == "nt" else "fluid_serve"
    default = ROOT / "build" / name
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--binary", type=Path, default=default if default.exists() else ROOT / name)
    parser.add_argument("--ultra", action="store_true", help="also check the default million-mass scenario")
    parser.add_argument("--volume", action="store_true", help="exercise the optional CPU volume solver on both large maps")
    parser.add_argument("--benchmark", action="store_true",
                        help="include --ultra and time 3 seconds of SSE delivery, excluding browser rendering")
    args = parser.parse_args()
    ultra = args.ultra or args.benchmark or args.volume
    with test_server(args.binary, ultra, args.volume) as port:
        audit(port, ultra, args.benchmark, args.volume)
    print("PASS isolated runtime audit")


if __name__ == "__main__":
    main()
