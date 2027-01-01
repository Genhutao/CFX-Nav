"""Use the C library from Python 3, with no pip dependencies.

python sdk/examples/game.py sdk/build/shared/cfx_nav.dll
"""
import ctypes as c
from pathlib import Path
import sys

u32, handle = c.c_uint32, c.c_void_p
u32p = c.POINTER(u32)
lib = c.CDLL(str(Path(sys.argv[1]).resolve(strict=True)))


class Move(c.Structure):
    _fields_ = [("slot", u32), ("cell", u32)]


def bind(name, result, *args):
    fn = getattr(lib, "cfx_nav_" + name)
    fn.restype, fn.argtypes = result, args
    return fn


create = bind("create", handle, u32, u32, u32, u32)
destroy = bind("destroy", None, handle)
build = bind("build", c.c_int32, handle, c.POINTER(c.c_uint8), u32, u32p, u32)
reserve_updates = bind("reserve_updates", c.c_int32, handle, u32, u32)
begin_build = bind("begin_build", c.c_int32, handle, u32p, u32)
write_tiles = bind("write_tiles", c.c_int32, handle, u32, c.POINTER(c.c_uint8), u32)
pump = bind("pump", c.c_int32, handle, u32)
next_batch = bind("next_batch", c.c_int32, handle, u32p, u32, u32p)
direction_codes = bind("direction_codes", c.c_int32, handle, u32p, u32, c.POINTER(c.c_uint8))
update_codes = bind("update_codes", c.c_int32, handle, c.POINTER(Move), u32, c.POINTER(c.c_uint8), u32)
cost_map = bind("cost_map", u32p, handle)
error = bind("error", c.c_char_p, c.c_int32)
query_create = bind("query_create", handle, u32)
query_destroy = bind("query_destroy", None, handle)
find_path = bind("find_path", c.c_int32, handle, handle, u32, u32, u32p, u32, u32p)


def check(code):
    if code < 0:
        raise RuntimeError(error(code).decode("ascii"))


nav = create(64, 32, 0, 0)
if not nav:
    raise MemoryError("Grid creation failed")
try:
    cells = (u32 * 3)(0, 64, 1024)
    walls = (c.c_uint8 * (64 * 32))()
    walls[30] = 1
    check(reserve_updates(nav, 0, 2))
    check(begin_build(nav, (u32 * 2)(63, 2047), 2))
    for first in range(0, len(walls), 512):
        chunk = (c.c_uint8 * 512).from_buffer(walls, first)
        check(write_tiles(nav, first, chunk, len(chunk)))
    # An engine can do one or more pump calls per frame.
    while True:
        result = pump(nav, 128)
        check(result)
        if not result:
            break
    costs = cost_map(nav)  # Borrowed until a map change or destroy.
    codes = (c.c_uint8 * len(cells))()
    check(direction_codes(nav, cells, len(cells), codes))
    expected = codes[1]
    check(update_codes(nav, (Move * 1)(Move(1, 0xffffffff)), 1, codes, len(codes)))
    if expected == 4 or codes[1] != 4:
        raise RuntimeError("Inactive slot should be stationary")
    check(update_codes(nav, (Move * 1)(Move(1, cells[1])), 1, codes, len(codes)))
    if codes[1] != expected:
        raise RuntimeError("Incorrect direction after slot reuse")
    for _ in range(80):
        check(next_batch(nav, cells, len(cells), cells))
        if 0xffffffff in cells or 30 in cells:
            raise RuntimeError("No valid route")
    if any(costs[cell] != 0 for cell in cells):
        raise RuntimeError("Unexpected endpoint")
    print("Reached goals", list(cells))
finally:
    destroy(nav)

# Point-to-point games can skip the field and supply a different goal each time.
QUERY_ONLY = 4
click = create(64, 32, QUERY_ONLY, 0)
query = query_create(2048)
try:
    if not click or not query:
        raise MemoryError("Path workspace creation failed")
    check(build(click, walls, 0, None, 0))
    path = (u32 * 32)()
    cost = u32()
    length = find_path(click, query, 0, 650, path, len(path), c.byref(cost))
    check(length)
    if length != 11 or cost.value != 140 or path[length-1] != 650:
        raise RuntimeError("Unexpected point-to-point route")
    print("Individual path", path[:length], "cost", cost.value)
finally:
    query_destroy(query)
    destroy(click)
