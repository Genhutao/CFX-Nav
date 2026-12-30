"""Run both local UIs in headless Chromium with real HTTP, SSE and canvas rendering.

python poc_fluid/audit_browser.py --fluid poc_fluid/build/fluid_serve.exe \
    --native pathfinder/native/build/cfx-nav.exe --screenshots poc_fluid/build/screens
"""

import argparse
import http.client
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time
from contextlib import contextmanager

from playwright.sync_api import expect, sync_playwright


ROOT = Path(__file__).resolve().parent.parent
HOST = "127.0.0.1"


def browser_path(playwright, override):
    if override:
        return override.resolve(strict=True)
    paths = [playwright.chromium.executable_path]
    for name in ("chromium", "chromium-browser", "google-chrome", "microsoft-edge"):
        paths.append(shutil.which(name))
    for root in ("ProgramFiles(x86)", "ProgramFiles", "LOCALAPPDATA"):
        if root in os.environ:
            base = Path(os.environ[root])
            paths.extend((base / "Microsoft/Edge/Application/msedge.exe",
                          base / "Google/Chrome/Application/chrome.exe"))
    for path in paths:
        if path and Path(path).is_file():
            return Path(path)
    raise FileNotFoundError("Install Playwright Chromium or specify --browser-path to Chromium or Edge")


@contextmanager
def server(binary, fluid, threads, volume=False):
    with socket.socket() as sock:
        sock.bind((HOST, 0))
        port = sock.getsockname()[1]
    address = f"{HOST}:{port}"
    args = [str(port), "rooms2k"] if fluid else ["-serve", address, "-scenario", "rooms2k"]
    if fluid and volume:
        args.append("volume")
    env = dict(os.environ, OMP_NUM_THREADS=str(threads))
    with subprocess.Popen([str(binary.resolve(strict=True)), *args], cwd=ROOT, env=env) as process:
        try:
            deadline = time.monotonic() + 15
            while process.poll() is None and time.monotonic() < deadline:
                conn = http.client.HTTPConnection(HOST, port, timeout=10)
                try:
                    conn.request("GET", "/")
                    with conn.getresponse() as response:
                        if response.status != 200 or not response.read():
                            raise RuntimeError(f"Homepage unavailable on {address}")
                    break
                except ConnectionRefusedError:
                    time.sleep(0.04)
                finally:
                    conn.close()
            else:
                raise RuntimeError(f"{binary} startup failed, exit code {process.poll()}")
            if process.poll() is not None:
                raise RuntimeError(f"{binary} failed to bind {address}")
            yield f"http://{address}/"
            if process.poll() is not None:
                raise RuntimeError(f"{binary} exited during browser test ({process.returncode})")
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.kill()


def check_canvas(page, empty=False):
    # Check rendered alpha rather than trusting the UI's point counters.
    page.wait_for_function("""empty => {
        const pixels = id => {
            const c = document.getElementById(id);
            const data = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
            let count = 0;
            for (let i = 3; i < data.length; i += 4) if (data[i]) count++;
            return count;
        };
        const view = document.getElementById('view');
        const points = pixels('agentView');
        return pixels('view') > view.width * view.height * 0.25 &&
               (empty ? points === 0 : points > 300);
    }""", arg=empty, polling=100)


def smoke(page, url, engine, screenshots, ultra, volume=False):
    fluid = engine == "fluid"
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))

    def console(message):
        if message.type == "error" and not message.location.get("url", "").endswith("/favicon.ico"):
            errors.append(message.text)

    page.on("console", console)
    page.set_default_timeout(8000)
    el = page.locator

    def click(selector, endpoint):
        with page.expect_response(url + "api/" + endpoint) as pending:
            el(selector).click()
        response = pending.value
        if not response.ok or response.json().get("ok") is not True:
            raise AssertionError(f"{engine}: {endpoint} failed ({response.status})")

    def scene(name):
        expect(el("#conn.live")).to_be_visible()
        expect(el("#scnBadge")).to_have_text(name)
        expect(el("#scnBtns .on")).to_have_attribute("data-s", name)
        expect(el("#notice")).to_be_empty()

    page.goto(url, wait_until="domcontentloaded")  # SSE never reaches networkidle.
    scene("rooms2k")
    expect(el("#engineNote")).to_be_visible(visible=fluid)
    expect(el("#modeBtns .on")).to_have_attribute("data-m", "flow" if fluid else "closed")
    for selector in ("[data-m=classic]", "[data-m=closed]", "[data-s=oppose2k]",
                     "[data-s=cross2k]", "#showHeat", "#showTrail", "#showCorr"):
        expect(el(selector)).to_be_enabled(enabled=not fluid)
    for selector in ("[data-m=flow]", "[data-s=open2k]", "#btnClear", "#btnInject", "#speed"):
        expect(el(selector)).to_be_enabled()
    page.wait_for_function("Number(document.querySelector('#sTick').textContent) > 0")
    check_canvas(page)
    click("#btnPause", "pause")
    expect(el("#btnPause")).to_contain_text("继续")
    expect(el("#sSimFps")).to_have_text("0")
    if not fluid:
        click("[data-m=flow]", "mode?m=flow")
        expect(el("#modeBtns .on")).to_have_attribute("data-m", "flow")

    click("#btnClear", "clear")
    expect(el("#autoRefill")).not_to_be_checked()
    expect(el("#sAlive")).to_have_text("0")
    expect(el("#sSamples")).to_have_text("0")
    check_canvas(page, empty=True)
    tick = el("#sTick").inner_text()
    click("#btnInject", "inject?n=500")
    expect(el("#sAlive")).to_have_text("500")
    expect(el("#sSamples")).to_have_text("500")
    check_canvas(page)
    expect(el("#sTick")).to_have_text(tick)

    click("[data-s=open2k]", "scenario?name=open2k")
    scene("open2k")
    check_canvas(page)
    # A fresh page must receive the real server-side scenario, playback and mode.
    page.reload(wait_until="domcontentloaded")
    scene("open2k")
    expect(el("#btnPause")).to_contain_text("继续")
    expect(el("#modeBtns .on")).to_have_attribute("data-m", "flow")
    expect(el("#sCor")).to_have_text("0")
    expect(el("#sFps")).to_have_text("0.0")
    check_canvas(page)
    tick = el("#sTick").inner_text()
    click("#btnPause", "pause")
    expect(el("#btnPause")).to_contain_text("暂停")
    expect(el("#sTick")).not_to_have_text(tick)
    scene("open2k")
    page.wait_for_function("Number(document.querySelector('#sFps').textContent) > 0 && "
                           "Number(document.querySelector('#sSimFps').textContent) > 0")
    if screenshots:
        screenshots.mkdir(parents=True, exist_ok=True)
        page.screenshot(path=screenshots / f"{engine}-open2k.png")
    if fluid and ultra:
        page.set_default_timeout(45000)
        click("#btnPause", "pause")
        expect(el("#btnPause")).to_contain_text("继续")
        click("[data-s=ultra600x]", "scenario?name=ultra600x")
        expect(el("#scnBadge")).to_have_text("ultra600x", timeout=30000)
        expect(el("#sSamples")).to_have_text("130,000")
        expect(el("#sAlive")).to_have_text("1,000,000")
        expect(el("#engineLabel")).to_have_attribute("data-solver", "volume" if volume else "fine")
        if volume:
            # Compare the browser's decoded arrays with a newly joined
            # legacy subscriber at the same paused tick.
            identical = page.evaluate("""() => new Promise((resolve, reject) => {
                if (!volumeBook || volumeBook.version !== mapVer) return resolve(false);
                const raw = new EventSource('/stream');
                const timeout = setTimeout(() => { raw.close(); reject(Error('legacy timeout')); }, 30000);
                raw.onerror = () => {clearTimeout(timeout); raw.close(); reject(Error('stream failed'));};
                raw.onmessage = event => {
                    clearTimeout(timeout);
                    raw.close();
                    try {
                        const m = JSON.parse(event.data);
                        const a = atob(m.pos), b = atob(m.st);
                        const view = new Uint8Array(agents.pos.buffer, agents.pos.byteOffset, agents.pos.byteLength);
                        if (m.t !== lastTick || m.mapVer !== mapVer || !m.paused ||
                            a.length !== view.length || b.length !== agents.n) return resolve(false);
                        for (let i=0; i<a.length; ++i) if (a.charCodeAt(i)!==view[i]) return resolve(false);
                        for (let i=0; i<b.length; ++i) if (b.charCodeAt(i)!==agents.st[i]) return resolve(false);
                        resolve(true);
                    } catch (error) { reject(error); }
                };
            })""")
            if not identical:
                raise AssertionError("Browser positions or states differ from full SSE snapshot")
            print("PASS Chromium regions1 decoding matches full SSE byte for byte", flush=True)
            # Typed array constructors truncate fractional lengths. Validate
            # every partial XY pair and a truncated corridor before decoding.
            rejected = page.evaluate("""() => {
                for (const [decode, size] of [[b64toF32,8], [b64toI32,24]]) {
                    for (let i = 1; i < size; ++i) {
                        try { decode(btoa('x'.repeat(size + i))); return false; }
                        catch (e) { if (!(e instanceof Error)) return false; }
                    }
                }
                return true;
            }""")
            if not rejected:
                raise AssertionError("Browser accepted a partial position or corridor record")
            print("PASS Chromium rejected truncated coordinates and corridors", flush=True)
        expect(el("#sFps")).to_have_text("0.0")
        check_canvas(page)
        if screenshots:
            page.screenshot(path=screenshots / "fluid-ultra600x.png")
        click("#btnPause", "pause")
        page.wait_for_function("Number(document.querySelector('#sTick').textContent) >= 12")
        # Count actual writes of new states to the point canvas, separately from
        # the browser animation callback frequency. No per-frame pixel readback.
        metrics = page.evaluate("""async () => {
            const ctx = document.querySelector('#agentView').getContext('2d');
            const write = ctx.putImageData;
            const tick = () => Number(document.querySelector('#sTick').textContent);
            let startTick = tick(), last = startTick, draws = 0, callbacks = 0;
            ctx.putImageData = function(...args) {
                const result = write.apply(this, args);
                if (last !== tick()) { last = tick(); draws++; }
                return result;
            };
            const start = performance.now();
            try {
                while (performance.now() - start < 4000) {
                    await new Promise(requestAnimationFrame);
                    callbacks++;
                }
                const seconds = (performance.now() - start)/1000;
                return {writes: draws/seconds, steps: (last-startTick)/seconds, raf: callbacks/seconds};
            } finally { ctx.putImageData = write; }
        }""")
        if metrics["writes"] <= 0:
            raise AssertionError("no new ultra canvas states")
        print(f"BENCH ultra600x Chromium: {metrics['writes']:.2f} point-canvas updates/s, "
              f"{metrics['steps']:.2f} steps/s, {metrics['raf']:.2f} animation callbacks/s", flush=True)
        scene("ultra600x")
    if errors:
        raise AssertionError(f"{engine}: browser errors: {errors[:5]}")
    print(f"PASS {engine}: controls, pause, empty canvas, +500, scene, reload, resume, no JS errors",
          flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--fluid", type=Path, required=True)
    parser.add_argument("--native", type=Path)
    parser.add_argument("--ultra", action="store_true", help="test million-mass canvas updates")
    parser.add_argument("--threads", type=int, default=2, help="OpenMP threads per server")
    parser.add_argument("--volume", action="store_true", help="select the volume solver for large fluid maps")
    parser.add_argument("--browser-path", type=Path, help="Chromium, Chrome or Edge executable")
    parser.add_argument("--screenshots", type=Path, help="optional output directory for open2k PNGs")
    args = parser.parse_args()
    with sync_playwright() as playwright:
        executable = browser_path(playwright, args.browser_path)
        print(f"Headless browser: {executable}", flush=True)
        browser = playwright.chromium.launch(executable_path=executable, headless=True)
        try:
            for engine, binary in (("fluid", args.fluid), ("native", args.native)):
                if binary:
                    with server(binary, engine == "fluid", args.threads, args.volume) as url:
                        page = browser.new_page(viewport={"width": 1440, "height": 960})
                        try:
                            smoke(page, url, engine, args.screenshots, args.ultra, args.volume)
                        finally:
                            page.close()
        finally:
            browser.close()


if __name__ == "__main__":
    main()
