// This measures a JS caller, including both typed-array copies. Use the
// same map geometry as bench_nav.cpp. Also runnable via test_wasm.py.
import createModule from "../build/wasm/cfx_nav.mjs";
import {NavGrid, NONE} from "../bindings/nav.mjs";

export async function benchmark() {
    const module = await createModule();
    const w = 2560, h = 1440;
    const tiles = new Uint8Array(w * h);
    for (let x = 15; x < w - 5; x += 32)
        for (let y = 0; y < h; y++) tiles[y * w + x] = (y + x) % 48 >= 8;
    const goals = new Uint32Array([w - 2, w * (h - 1) - 2]);
    const cells = new Uint32Array(100000);
    let seed = 777;
    for (let i = 0; i < cells.length;) {
        seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
        if (!tiles[seed % tiles.length]) cells[i++] = seed % tiles.length;
    }
    const grid = new NavGrid(module, w, h, 0, 32);
    const dirs = new Float32Array(cells.length * 2), next = new Uint32Array(cells.length);
    const xy = new Float32Array(260000);
    const summary = {};
    function test(label, fn, prepare = null) {
        const times = [];
        for (let i = 0; i < 272; i++) {
            if (prepare) prepare(i);
            const start = performance.now();
            fn();
            const elapsed = (performance.now() - start) * 1000;
            if (i >= 16) times.push(elapsed);
        }
        times.sort((a, b) => a - b);
        summary[label] = [50, 95, 99].map(p => Math.round(times[Math.ceil(p * times.length / 100) - 1]));
    }
    try {
        const start = performance.now();
        grid.build(tiles, goals);
        summary.buildMs = Math.round(performance.now() - start);
        grid.spawnUniform(1e6, 40);
        test("next100kUs", () => grid.nextBatch(cells, next));
        test("directions100kUs", () => grid.directions(cells, dirs));
        const codes = new Uint8Array(cells.length);
        test("codes100kUs", () => grid.directionCodes(cells, codes));
        // One million stable slots. A simulation would emit these pairs during
        // its movement pass. Only the ABI call and the JS transfers are timed.
        const slots = new Uint32Array(1000000);
        for (let i = 0; i < slots.length; i++) slots[i] = cells[i % cells.length];
        const cache = grid.directionCodes(slots, new Uint8Array(slots.length));
        for (const stride of [100, 20]) {
            const moves = new Uint32Array(2 * slots.length / stride);
            test("changed" + (100/stride) + "pctUs", () => grid.updateCodes(moves, cache), frame => {
                for (let j = 0, i = frame % stride; i < slots.length; i += stride) {
                    moves[j++] = i;
                    moves[j++] = slots[i] = cells[(i + frame + 1) % cells.length];
                }
            });
            const full = grid.directionCodes(slots, new Uint8Array(slots.length));
            if (!cache.every((code, i) => code === full[i])) throw new Error("wrong cached direction");
        }
        let count;
        test("tickAndSample130kUs", () => { grid.step(.0625); count = grid.sample(xy); });
        if (grid.stats().ticks !== 272 || count !== 130000 || next.includes(NONE))
            throw new Error("invalid benchmark output");
        for (let i = 0; i < count; i++) {
            const x = xy[i * 2], y = xy[i * 2 + 1];
            if (!(x >= 0 && x < w && y >= 0 && y < h) || tiles[Math.floor(y) * w + Math.floor(x)])
                throw new Error("sample outside the map or in a wall");
        }
        return summary;
    } finally {
        grid.dispose();
    }
}
if (typeof process !== "undefined" && process.versions?.node)
    console.log("Node.js, P50/P95/P99", await benchmark());
