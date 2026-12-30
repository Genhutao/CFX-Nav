"""Compare packed and legacy SSE bodies, including map changes and reconnect."""
import argparse
import base64
import os
import struct
from pathlib import Path

from audit_web_runtime import ROOT, benchmark_ultra, check, request, stream, test_server, validate


def decode(data):
    return base64.b64decode(data, validate=True)


class Book:
    version = None

    def expand(self, frame):
        check(frame["encoding"] == "regions1" and "st" not in frame, "not a packed snapshot")
        n = frame["regionCount"]
        if "map" in frame:
            self.version = frame["mapVer"]
            self.starts = struct.unpack(f"<{n+1}I", decode(frame["starts"]))
            self.xy = decode(frame["dictionary"])
            check(self.starts[0] == 0 and self.starts[-1]*8 == len(self.xy), "bad dictionary length")
            check(all(a <= b for a, b in zip(self.starts, self.starts[1:])), "bad offsets")
        else:
            check("starts" not in frame and "dictionary" not in frame, "unneeded dictionary")
        check(frame["mapVer"] == self.version and len(self.starts) == n+1, "wrong map version")
        coords, offset = bytearray(), 0
        literal = decode(frame["pos"])
        for i, count in enumerate(struct.unpack(f"<{n}i", decode(frame["runs"]))):
            if count < 0:
                end = offset - count * 8
                coords.extend(literal[offset:end])
                offset = end
            else:
                start = self.starts[i]
                check(start+count <= self.starts[i+1], "prefix outside region")
                coords.extend(self.xy[8*start:8*(start+count)])
        check(offset == len(literal), "extra or missing literal")
        check(len(coords) == frame["sampleCount"]*8, "wrong count")
        return coords


def compare(raw, packed, book):
    for key in ("t", "mapVer", "paused", "solver", "sampleCount", "stats"):
        check(raw[key] == packed[key], f"snapshot mismatch {key}")
    check("encoding" not in raw, "unexpected change to legacy stream")
    if "map" in raw and "map" in packed:
        check(raw["map"] == packed["map"], "different maps")
    if packed["solver"] == "fine":
        check("encoding" not in packed and raw["pos"] == packed["pos"] and raw["st"] == packed["st"],
              "fine fallback mismatch")
    else:
        check(book.expand(packed) == decode(raw["pos"]), "coordinates differ from legacy")
        check(decode(raw["st"]) == bytes(raw["sampleCount"]), "unexpected fluid states")


def audit(port, benchmark):
    check(request(port, "/api/pause", timeout=20)["paused"], "expected running solver")
    with stream(port, compact=True, reset=True) as packed:
        book = Book()
        first = packed(timeout=30)
        book.expand(first)
        if benchmark:
            benchmark_ultra(port, packed)
            # Intentionally skip the intermediate packets above. Each packed
            # snapshot must work with only the current map's original book.
            first = packed(lambda f: f["paused"], timeout=20)
        with stream(port, reset=True) as legacy:
            raw = legacy(timeout=30)
            check(raw["sampleCount"] == 130000, "unexpected large preview")
            bitmap = validate(raw, "ultra600x", 1_000_000)
            compare(raw, first, book)
            x, y = next((int(x), int(y)) for x, y in struct.iter_unpack("<ff", decode(raw["pos"]))
                        if 3 < x < 2557 and 3 < y < 1437)
            print("PASS 130,000 coordinates identical after skipped frames and a paused late join")
            for url, name, total in (
                (f"wall?x={x}&y={y}&r=1&b=1", "ultra600x", 1_000_000),
                (f"wall?x={x}&y={y}&r=1&b=0", "ultra600x", 1_000_000),
                ("clear", "ultra600x", 0),
                ("inject?n=1", "ultra600x", 1),
                ("scenario?name=rooms2k", "rooms2k", 2000),
                ("scenario?name=mega30x", "mega30x", 50000),
                ("clear", "mega30x", 0),
                ("inject?n=1000000", "mega30x", 1_000_000),
            ):
                request(port, "/api/" + url, timeout=45)
                # Let the packed subscriber finish first. Both readers must
                # still see the exact same paused state.
                current = packed(timeout=30)
                raw = legacy(timeout=30)
                compare(raw, current, book)
                bitmap = validate(raw, name, total, None if "map" in raw else bitmap)
        # Mass can exceed the preview cap while the sampled points are still
        # uniform. Let traffic converge before testing crowded subcell positions.
        request(port, "/api/speed?x=32")
        check(not request(port, "/api/pause")["paused"], "resume failed")
        packed(lambda f: f["t"] >= 320 and bool(f["pos"]), timeout=30)
        check(request(port, "/api/pause")["paused"], "pause failed")
        current = packed(lambda f: f["paused"], timeout=30)
        check(bool(current["pos"]), "dense test must exercise literal coordinates")
        with stream(port, reset=True) as legacy, stream(port, compact=True, reset=True) as reconnect:
            raw = legacy(timeout=30)
            validate(raw, "mega30x", 1_000_000)
            compare(raw, current, book)
            compare(raw, reconnect(timeout=30), Book())
        print("PASS identical full and packed SSE after edits, clear, injection, fallback, dense cells, reconnect")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build" /
                        ("fluid_serve.exe" if os.name == "nt" else "fluid_serve"))
    parser.add_argument("--benchmark", action="store_true")
    args = parser.parse_args()
    with test_server(args.binary, True, True) as port:
        audit(port, args.benchmark)
