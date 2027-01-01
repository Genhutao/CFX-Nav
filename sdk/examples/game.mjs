import createNav from "../build/wasm/cfx_nav.mjs";
import {NavGrid, NONE, QUERY_ONLY, STALE} from "../bindings/nav.mjs";

const wasm = await createNav();
const grid = new NavGrid(wasm, 64, 32);
const crowd = new NavGrid(wasm, 64, 32, 0, 8);
const click = new NavGrid(wasm, 64, 32, QUERY_ONLY);
const tiles = new Uint8Array(64 * 32);
const goals = new Uint32Array([63, 2047]);
function check(value) { if (!value) throw new Error("unexpected navigation result"); }

try {
    click.build(tiles);
    check(click.findPath(0, 650).cost === 140);
    click.beginQuery(0, 650);
    check(!click.pumpQuery(4));
    while (!click.pumpQuery(4)) {}
    const short = new Uint32Array(2);
    check(click.queryResult(short).length === 11 && short[1] === 65);
    click.patch(new Uint32Array([650, 1]));
    let stale = false;
    try { click.queryResult(short); } catch (e) { stale = e.code === STALE; }
    check(stale);
    check(click.findPath(0, 650).length === 0 && click.stats().version === 2);
    grid.reserveUpdates(2, 2, 512);
    grid.beginBuild(goals);
    for (let first = 0; first < tiles.length; first += 512)
        grid.writeTiles(first, tiles.subarray(first, first + 512));
    while (!grid.pump(128)) check(grid.next(0) === NONE);
    check(grid.stats().version === 1);
    grid.beginUpdate(new Uint32Array([30, 1]));
    let calls = 0;
    while (!grid.pump(128)) {
        check(grid.next(30) !== NONE);
        calls++;
    }
    check(calls > 0 && grid.next(30) === NONE);
    grid.reserveQuery(2048);
    const detour = new Uint32Array(32);
    const result = grid.findPath(0, 650, detour);
    check(result.length === 11 && result.cost === 140 && detour[10] === 650);
    check(grid.findPath(0, 30).length === 0);
    const ids = new Uint32Array([0, 64, 1024]);
    const codes = grid.directionCodes(ids, new Uint8Array(ids.length));
    check(codes[0] !== 4 && codes[1] !== 4);
    const before = codes[0];
    grid.updateCodes(new Uint32Array([1, 0, 1, NONE]), codes);
    check(codes[0] === before && codes[1] === 4);
    let rejected = false;
    try { grid.updateCodes(new Uint32Array([0, NONE, 3, 64]), codes); }
    catch { rejected = true; }
    check(rejected && codes[0] === before);
    const dirs = new Float32Array(2 * ids.length);
    grid.directions(ids, dirs);
    const path = new Uint32Array(grid.path(0));
    check(grid.path(0, path) === path.length && path[0] === 0 && !path.includes(30));
    grid.nextBatch(ids);
    check(ids[0] === path[1] && Math.abs(Math.hypot(dirs[0], dirs[1]) - 1) < 1e-5);
    crowd.build(tiles, goals);
    crowd.spawnUniform(1_000_000, 20);
    crowd.step(.0625, 60);
    const preview = new Float32Array(1024);
    const n = crowd.sample(preview);
    const stats = crowd.stats();
    check(n === 512 && stats.ticks === 60 && stats.spawned === 1_000_000);
    check(Math.abs(stats.remaining + stats.arrived - stats.spawned) < 1e-5);
    console.log("PASS WebAssembly", {calls, cells: path.length, samples: n, ticks: stats.ticks});
} finally {
    grid.dispose();
    crowd.dispose();
    click.dispose();
}
