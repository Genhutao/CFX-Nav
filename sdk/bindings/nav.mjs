// Pass an initialized Emscripten module to NavGrid. Keep the module and
// grid alive across game ticks. JS owns all supplied arrays. Wasm buffers
// grow only when a larger input or output first arrives.
export const NONE = 0xffffffff;
export const FOUR_WAY = 1, TERRAIN = 2, QUERY_ONLY = 4;
export const LIMIT = -8, STALE = -9;

function u32(n) {
    if (!Number.isInteger(n) || n < 0 || n > NONE) throw new RangeError("expected uint32");
    return n;
}
function typed(array, ctor) {
    if (!(array instanceof ctor)) throw new TypeError("expected " + ctor.name);
    return array;
}

export class NavGrid {
    constructor(module, width, height, flags = 0, side = 0) {
        this.m = module;
        if ((module._cfx_nav_version() >>> 16) !== 1) throw new Error("CFX Nav ABI mismatch");
        this.handle = module._cfx_nav_create(u32(width), u32(height), u32(flags), u32(side));
        if (!this.handle) throw new Error("invalid grid or out of memory");
        this.width = width;
        this.height = height;
        this.slots = [];
        this.query = 0;
    }
    _check(result) {
        if (result < 0) {
            const e = new Error(this.m.UTF8ToString(this.m._cfx_nav_error(result)));
            e.code = result;
            throw e;
        }
        return result;
    }
    _reserve(id, bytes) {
        if (!this.handle) throw new Error("grid disposed");
        if (bytes === 0) return 0;
        let s = this.slots[id];
        if (s && s.size >= bytes) return s.ptr;
        const ptr = this.m._malloc(u32(bytes));
        if (!ptr) throw new Error("Wasm buffer allocation failed");
        if (s) this.m._free(s.ptr);
        this.slots[id] = {ptr, size: bytes};
        return ptr;
    }
    _ids(ids, slot = 1) {
        const ptr = this._reserve(slot, typed(ids, Uint32Array).byteLength);
        this.m.HEAPU32.set(ids, ptr >>> 2);
        return ptr;
    }
    build(tiles, goals = null, stride = this.width) {
        typed(tiles, Uint8Array);
        if (stride === 0) stride = this.width;
        if (u32(stride) < this.width || tiles.length < stride * (this.height - 1) + this.width)
            throw new RangeError("invalid tile length or stride");
        const data = this._reserve(0, tiles.byteLength);
        this.m.HEAPU8.set(tiles, data);
        this._check(this.m._cfx_nav_build(this.handle, data, stride,
            goals === null ? 0 : this._ids(goals), goals === null ? 0 : goals.length));
    }
    patch(pairs) {
        if (pairs.length % 2) throw new RangeError("edits must be cell, value pairs");
        this._check(this.m._cfx_nav_patch(this.handle, this._ids(pairs), pairs.length / 2));
    }
    retarget(goals) {
        this._check(this.m._cfx_nav_retarget(this.handle, this._ids(goals), goals.length));
    }
    reserveUpdates(edits, goals, chunkBytes = 0) {
        this._reserve(1, 8 * u32(edits));
        this._reserve(3, 4 * u32(goals));
        this._reserve(0, u32(chunkBytes));
        this._check(this.m._cfx_nav_reserve_updates(this.handle, edits, goals));
    }
    beginBuild(goals) {
        this._check(this.m._cfx_nav_begin_build(this.handle, this._ids(goals, 3), goals.length));
    }
    writeTiles(first, tiles) {
        const data = this._reserve(0, typed(tiles, Uint8Array).byteLength);
        this.m.HEAPU8.set(tiles, data);
        this._check(this.m._cfx_nav_write_tiles(this.handle, u32(first), data, tiles.length));
    }
    beginUpdate(pairs, goals = null) {
        if (pairs && pairs.length % 2) throw new RangeError("edits must be cell, value pairs");
        this._check(this.m._cfx_nav_begin_update(this.handle,
            pairs ? this._ids(pairs) : 0, pairs ? pairs.length / 2 : 0,
            goals ? this._ids(goals, 3) : 0, goals ? goals.length : 0));
    }
    pump(units) { return this._check(this.m._cfx_nav_pump(this.handle, u32(units))) === 0; }
    cancelUpdate() { this.m._cfx_nav_cancel_update(this.handle); }
    next(cell) { return this.m._cfx_nav_next(this.handle, u32(cell)) >>> 0; }
    nextBatch(cells, out = cells) {
        if (typed(out, Uint32Array).length < cells.length) throw new RangeError("output too small");
        const ptr = this._ids(cells);
        this._check(this.m._cfx_nav_next_batch(this.handle, ptr, cells.length, ptr));
        const start = ptr >>> 2;
        out.set(this.m.HEAPU32.subarray(start, start + cells.length));
        return out;
    }
    _floats(cells, out, operation, stride) {
        const n = cells.length * stride;
        if (typed(out, Float32Array).length < n) throw new RangeError("output too small");
        const src = this._ids(cells), dst = this._reserve(2, n * 4);
        this._check(operation(this.handle, src, cells.length, dst));
        out.set(this.m.HEAPF32.subarray(dst >>> 2, (dst >>> 2) + n));
        return out;
    }
    directions(cells, xy) { return this._floats(cells, xy, this.m._cfx_nav_directions, 2); }
    directionCodes(cells, out) {
        if (typed(out, Uint8Array).length < cells.length) throw new RangeError("output too small");
        const src = this._ids(cells), dst = this._reserve(6, cells.length);
        this._check(this.m._cfx_nav_direction_codes(this.handle, src, cells.length, dst));
        out.set(this.m.HEAPU8.subarray(dst, dst + cells.length));
        return out;
    }
    // JS owns the cache. The native call validates all indices before writing.
    // Only changed slots cross back into JS, even after a Wasm heap growth.
    updateCodes(pairs, out) {
        if (pairs.length % 2) throw new RangeError("moves must be slot, cell pairs");
        const src = this._ids(pairs), dst = this._reserve(6, typed(out, Uint8Array).length);
        this._check(this.m._cfx_nav_update_codes(this.handle, src, pairs.length / 2, dst, out.length));
        const ids = this.m.HEAPU32, heap = this.m.HEAPU8;
        for (let i = 0; i < pairs.length; i += 2) {
            const slot = ids[(src >>> 2) + i];
            out[slot] = heap[dst + slot];
        }
        return out;
    }
    density(cells, rho) { return this._floats(cells, rho, this.m._cfx_nav_density, 1); }
    path(start, out = null) {
        const ptr = out ? this._reserve(1, typed(out, Uint32Array).byteLength) : 0;
        const length = this._check(this.m._cfx_nav_path(this.handle, u32(start), ptr, out ? out.length : 0));
        if (out) out.set(this.m.HEAPU32.subarray(ptr >>> 2, (ptr >>> 2) + Math.min(length, out.length)));
        return length;
    }
    reserveQuery(maxNodes) {
        if (!this.handle) throw new Error("grid disposed");
        const q = this.m._cfx_nav_query_create(u32(maxNodes));
        if (!q) throw new RangeError("invalid query size or out of memory");
        if (this.query) this.m._cfx_nav_query_destroy(this.query);
        this.query = q;
    }
    findPath(start, goal, out = null) {
        if (!this.query) this.reserveQuery(Math.min(8192, this.width * this.height));
        return this._pathOutput(out, u32(start), u32(goal));
    }
    beginQuery(start, goal) {
        if (!this.query) this.reserveQuery(Math.min(8192, this.width * this.height));
        this._check(this.m._cfx_nav_query_begin(this.handle, this.query, u32(start), u32(goal)));
    }
    pumpQuery(units) {
        return this._check(this.m._cfx_nav_query_pump(this.handle, this.query, u32(units))) === 0;
    }
    queryResult(out = null) { return this._pathOutput(out); }
    _pathOutput(out, start, goal) {
        const ptr = out ? this._reserve(1, typed(out, Uint32Array).byteLength) : 0;
        const cost = this._reserve(5, 4);
        const cap = out ? out.length : 0;
        const length = this._check(start === undefined
            ? this.m._cfx_nav_query_result(this.handle, this.query, ptr, cap, cost)
            : this.m._cfx_nav_find_path(this.handle, this.query, start, goal, ptr, cap, cost));
        if (out) out.set(this.m.HEAPU32.subarray(ptr >>> 2, (ptr >>> 2) + Math.min(length, out.length)));
        return {length, cost: this.m.HEAPU32[cost >>> 2]};
    }
    spawn(cell, mass) { this._check(this.m._cfx_nav_spawn(this.handle, u32(cell), mass)); }
    spawnUniform(mass, minCost = 0) {
        this._check(this.m._cfx_nav_spawn_uniform(this.handle, mass, u32(minCost)));
    }
    congestion(drag, minimum) { this._check(this.m._cfx_nav_congestion(this.handle, drag, minimum)); }
    step(speed, ticks = 1) { this._check(this.m._cfx_nav_step(this.handle, speed, u32(ticks))); }
    clear() { this._check(this.m._cfx_nav_clear(this.handle)); }
    sample(xy) {
        const ptr = this._reserve(2, typed(xy, Float32Array).byteLength);
        const n = this._check(this.m._cfx_nav_sample(this.handle, ptr, Math.floor(xy.length / 2)));
        xy.set(this.m.HEAPF32.subarray(ptr >>> 2, (ptr >>> 2) + 2 * n));
        return n;
    }
    stats() {
        const ptr = this._reserve(4, 40);
        this._check(this.m._cfx_nav_stats(this.handle, ptr));
        const view = new DataView(this.m.HEAPU8.buffer, ptr, 40);
        return {
            version: view.getUint32(0, true), regions: view.getUint32(4, true),
            ticks: Number(view.getBigUint64(8, true)), spawned: view.getFloat64(16, true),
            remaining: view.getFloat64(24, true), arrived: view.getFloat64(32, true)
        };
    }
    dispose() {
        if (!this.handle) return;
        this.m._cfx_nav_destroy(this.handle);
        if (this.query) this.m._cfx_nav_query_destroy(this.query);
        this.query = 0;
        for (const slot of this.slots) if (slot) this.m._free(slot.ptr);
        this.handle = 0;
        this.slots.length = 0;
    }
}
