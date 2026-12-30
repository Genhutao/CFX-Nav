"""Build the same C API for browsers and Node with Emscripten. No server code."""
import argparse
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="em++", help="path to em++, em++.bat or em++.py")
    parser.add_argument("--out", type=Path, default=ROOT / "build" / "wasm")
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(exist_ok=True, parents=True)
    header = (ROOT / "include" / "cfx_nav.h").read_text(encoding="utf8")
    exports = ["_malloc", "_free"] + ["_" + name for name in re.findall(r"\b(cfx_nav_\w+)\s*\(", header)]
    compiler = [sys.executable, args.compiler] if args.compiler.endswith(".py") else [args.compiler]
    subprocess.run(compiler + [
        str(ROOT / "src" / "cfx_nav.cpp"), "-I" + str(ROOT / "include"),
        "-std=c++17", "-O3", "-fexceptions", "--no-entry",
        "-sALLOW_MEMORY_GROWTH=1", "-sABORTING_MALLOC=0",
        "-sMODULARIZE=1", "-sEXPORT_ES6=1", "-sENVIRONMENT=web,worker,node",
        "-sEXPORTED_FUNCTIONS=" + ",".join(exports),
        "-sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAPU32,HEAPF32,UTF8ToString",
        "-o", str(out / "cfx_nav.mjs")
    ], check=True)


if __name__ == "__main__":
    main()
