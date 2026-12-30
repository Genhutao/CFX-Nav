"""Load the packaged ES module over local HTTP in headless Chromium."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread
import argparse
from playwright.sync_api import sync_playwright

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--browser-path")
parser.add_argument("--benchmark", action="store_true")
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
with ThreadingHTTPServer(("127.0.0.1", 0), partial(SimpleHTTPRequestHandler, directory=str(root))) as server:
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(executable_path=args.browser_path, headless=True)
            try:
                page = browser.new_page()
                page.goto(f"http://127.0.0.1:{server.server_port}/")
                result = page.evaluate("""async () => {
                    await import('/examples/game.mjs');
                    const {default:create} = await import('/build/wasm/cfx_nav.mjs');
                    const {NavGrid, FOUR_WAY, TERRAIN, NONE} = await import('/bindings/nav.mjs');
                    const mod = await create();
                    const grid = new NavGrid(mod, 4, 2, FOUR_WAY | TERRAIN);
                    const large = new NavGrid(mod, 1024, 1024, 0, 16);
                    try {
                        grid.build(new Uint8Array([1,15,1,1,1,1,1,1]),new Uint32Array([3]));
                        if (grid.next(0)!==4) throw new Error("terrain");
                        grid.patch(new Uint32Array([1,1]));
                        if (grid.next(0)!==1) throw new Error("repair");
                        grid.retarget(new Uint32Array([7]));
                        if (grid.next(7)!==7 || grid.next(100)!==NONE) throw new Error("goal");
                        const codes = grid.directionCodes(new Uint32Array([0,7]),new Uint8Array(2));
                        const first = codes[0];
                        large.build(new Uint8Array(1024*1024),new Uint32Array([1024*1024-1]));
                        grid.updateCodes(new Uint32Array([1,0]),codes);
                        if (first===4 || codes[0]!==first || codes[1]!==first)
                            throw new Error("direction code cache corrupted after memory growth");
                        large.spawnUniform(1e6);
                        large.step(.0625, 20);
                        const xy = new Float32Array(2 * 130000);
                        const samples = large.sample(xy);
                        const ids = new Uint32Array([0,7]);
                        grid.nextBatch(ids);
                        if (samples!==130000 || ids[1]!==7 || large.stats().ticks!==20)
                            throw new Error("heap growth changed the old handle");
                        const mass = new Float32Array(2);
                        large.density(ids,mass);
                        if (!(mass[0]>0)) throw new Error("density");
                        large.clear();
                        if (large.sample(xy)!==0) throw new Error("clear");
                        return {samples, engine: "Chromium WebAssembly"};
                    } finally { large.dispose(); grid.dispose(); }
                }""")
                print("PASS", result)
                if args.benchmark:
                    timings = page.evaluate("""async () => {
                        const bench = await import('/tests/bench_wasm.mjs');
                        return await bench.benchmark();
                    }""")
                    print("Chromium P50/P95/P99", timings)
            finally:
                browser.close()
    finally:
        server.shutdown()
