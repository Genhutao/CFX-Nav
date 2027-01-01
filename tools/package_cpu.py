"""Pack verified CFX Nav builds without caches, compiler files or unrelated projects."""
import argparse
import hashlib
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
SDK = [
    "LICENSE", "sdk/LICENSE",
    "sdk/README.md", "sdk/CMakeLists.txt", "sdk/build-windows.ps1", "sdk/build-msvc.ps1",
    "sdk/build_wasm.py", "sdk/build/wasm/cfx_nav.mjs", "sdk/build/wasm/cfx_nav.wasm",
    "sdk/build/static/libcfx_nav.a", "sdk/build/static/test_resources.exe",
    "docs/CFX_NAV_CPU_RESULTS.md", "docs/cpu/checks.txt", "docs/cpu/run-1.txt",
    "docs/cpu/run-2.txt", "docs/cpu/run-3.txt", "docs/cpu/actors-before.txt", "docs/cpu/actors-scheduled.txt",
    "docs/FLOW.md", "docs/flow/checks.txt", "docs/flow/medians.csv", "docs/flow/memory.csv",
    "docs/flow/modes.csv", "docs/flow/rounds.csv", "docs/flow/web.txt",
]
SDK += ["sdk/build/shared/" + f for f in (
    "cfx_nav.dll", "libcfx_nav.dll.a", "cfx_game.exe", "cfx_steering.exe", "Game.exe",
    "test_routes.exe", "test_mass.exe", "test_jobs.exe", "bench_nav.exe", "bench_jobs.exe", "bench_flow.exe")]
INSTALLED_HEADERS = {}
for kind in ("msvc-release", "msvc-static"):
    prefix = "sdk/build/" + kind + "/install/"
    INSTALLED_HEADERS[prefix + "include/cfx_nav.h"] = "sdk/include/cfx_nav.h"
    INSTALLED_HEADERS[prefix + "include/heading_cache.hpp"] = "sdk/examples/heading_cache.hpp"
    INSTALLED_HEADERS[prefix + "include/batch_jobs.hpp"] = "sdk/examples/batch_jobs.hpp"
    SDK += [prefix + f for f in ("lib/cfx_nav.lib",
            "lib/cmake/cfx_nav/cfx_navConfig.cmake", "lib/cmake/cfx_nav/cfx_navConfig-release.cmake")]
SDK.extend(INSTALLED_HEADERS)
SDK += ["sdk/build/msvc-release/install/bin/" + f for f in ("cfx_nav.dll", "game_rust.exe")]

WEB = [
    "README.md", "build-windows.ps1", "tools/package_cpu.py", "tools/measure_cpu.py", "docs/HTTP_SSE.md",
    "tools/measure_flow.py",
]
WEB += ["pathfinder/native/" + f for f in (
    "go.mod", "cfx_core.cpp", "cfx_extents.cpp", "cfx_extents.h", "cfx_extents_internal.hpp", "cfx_main.go",
    "cfx_main_test.go", "ui.html", "tests/audit_agents.cpp", "build/cfx-nav.exe",
    "build/audit_agents.exe", "tests/audit_flow.cpp", "build/audit_flow.exe")]
WEB += ["poc_fluid/" + f for f in (
    "fluid_serve.cpp", "fluid_http.h", "fluid_base64.h", "audit_browser.py", "audit_fluid.cpp",
    "audit_web_runtime.py", "audit_regions.py", "audit_game_jobs.py", "audit_volume.cpp", "audit_base64.cpp",
    "reference/mega30x.csv", "reference/ultra600x.csv", "build/fluid_serve.exe",
    "build/audit_fluid.exe", "build/audit_volume.exe", "build/audit_base64.exe")]


def digest(content):
    return hashlib.sha256(content).hexdigest()


def sources():
    # A checkout missing source files must not pass on existing binaries.
    # Explicit inputs also keep local experiments and build caches private.
    for folder, names in (
        ("include", ("cfx_nav.h",)),
        ("src", ("cfx_nav.cpp", "route_grid.hpp", "route_update.hpp", "span_field.hpp", "path_query.hpp", "mass_grid.hpp")),
        ("bindings", ("CfxNav.cs", "nav.mjs", "nav.rs")),
        ("examples", ("game.c", "steering.cpp", "heading_cache.hpp", "batch_jobs.hpp",
                      "Game.cs", "game.rs", "game.mjs", "game.py")),
        ("tests", ("test_routes.cpp", "test_mass.cpp", "test_jobs.cpp", "test_resources.cpp", "test_wasm.py",
                   "bench_nav.cpp", "bench_jobs.cpp", "bench_flow.cpp", "bench_wasm.mjs")),
        ("tests/consumer", ("CMakeLists.txt", "consumer.c", "consumer.cpp")),
    ):
        for name in names:
            yield f"sdk/{folder}/{name}"


def validate_inputs(files):
    invalid = []
    for name in files:
        path = (ROOT / name).resolve()
        if ROOT not in path.parents or not path.is_file() or not path.stat().st_size:
            invalid.append(name)
    if invalid:
        raise ValueError("missing or invalid archive inputs: " + ", ".join(invalid))
    if "sdk/LICENSE" in files and (ROOT / "sdk/LICENSE").read_bytes() != (ROOT / "LICENSE").read_bytes():
        raise ValueError("sdk/LICENSE must match the repository LICENSE")
    for installed, source in INSTALLED_HEADERS.items():
        if installed in files and (ROOT / installed).read_bytes() != (ROOT / source).read_bytes():
            raise ValueError(f"stale installed header {installed}, reinstall the SDK before packaging")


def pack(dest, files):
    paths = sorted(set(files))
    if len(paths) != len(set(n.casefold() for n in paths)):
        raise ValueError("case-insensitive path collision")
    validate_inputs(paths)
    sums = {}
    with ZipFile(dest, "x", compression=ZIP_DEFLATED, compresslevel=6) as archive:
        for name in paths:
            data = (ROOT / name).read_bytes()
            sums[name] = digest(data)
            archive.writestr(name, data)
        archive.writestr("MANIFEST.sha256", "".join(f"{value}  {name}\n" for name, value in sums.items()))
    with ZipFile(dest) as archive:
        if archive.testzip() is not None:
            raise ValueError("archive CRC error")
        for name, value in sums.items():
            if digest(archive.read(name)) != value:
                raise ValueError("payload changed: " + name)
    print(f"{dest.name} {len(paths)} payloads {dest.stat().st_size} bytes SHA256 {digest(dest.read_bytes())}",
          flush=True)


def exercise(path, full):
    # Only the just-created archive is unpacked, into a new temporary directory.
    with tempfile.TemporaryDirectory(prefix="cfx-release-") as folder:
        cwd = Path(folder)
        with ZipFile(path) as archive:
            archive.extractall(cwd)
        for line in (cwd / "MANIFEST.sha256").read_text("utf8").splitlines():
            expected, name = line.split("  ", 1)
            if digest((cwd / name).read_bytes()) != expected:
                raise ValueError("extracted file mismatch " + name)

        def run(program, *args):
            subprocess.run([str(program), *args], cwd=cwd, check=True, timeout=240)

        print("Checking clean extraction of " + path.name, flush=True)
        for filename in ("cfx_game", "cfx_steering", "Game", "test_routes", "test_mass", "test_jobs"):
            run(cwd / "sdk/build/shared" / (filename + ".exe"))
        run(cwd / "sdk/build/static/test_resources.exe")
        run(cwd / "sdk/build/shared/bench_flow.exe", "--stream", "--samples", "1")
        run(cwd / "sdk/build/msvc-release/install/bin/game_rust.exe")
        run(sys.executable, "-B", "sdk/examples/game.py", "sdk/build/shared/cfx_nav.dll")
        run("node", "sdk/examples/game.mjs")
        if full:
            run(cwd / "poc_fluid/build/audit_base64.exe")
            run(cwd / "pathfinder/native/build/audit_agents.exe")
            run(cwd / "pathfinder/native/build/audit_flow.exe", "--stress")
            run(sys.executable, "-B", "poc_fluid/audit_web_runtime.py")
            run(sys.executable, "-B", "poc_fluid/audit_regions.py")
        print("PASS clean extraction " + path.name, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", required=True, help="unique release label, e.g. YYYYMMDD")
    parser.add_argument("--out", type=Path, default=ROOT / "archives")
    parser.add_argument("--verify", action="store_true", help="also run the extracted x64 examples and smoke tests")
    args = parser.parse_args()
    if not re.fullmatch("[a-zA-Z0-9._-]+", args.tag):
        parser.error("invalid tag")
    payload = SDK + list(sources())
    validate_inputs(payload + WEB)
    args.out.mkdir(parents=True, exist_ok=True)
    # Validate both packages before exposing either final name.
    with tempfile.TemporaryDirectory(prefix="cfx-pack-", dir=args.out) as staging:
        pairs = []
        for stem, full in (("SDK", False), ("Windows-x64", True)):
            filename = f"CFX-Nav-CPU-{stem}-{args.tag}.zip"
            path = Path(staging) / filename
            dest = args.out / filename
            if dest.exists():
                raise FileExistsError(dest)
            pack(path, payload + WEB if full else payload)
            if args.verify:
                exercise(path, full)
            pairs.append((path, dest))
        for source, target in pairs:
            with source.open("rb") as src, target.open("xb") as dst:
                shutil.copyfileobj(src, dst)
            if digest(source.read_bytes()) != digest(target.read_bytes()):
                raise ValueError("final copy mismatch: " + target.name)


if __name__ == "__main__":
    main()
