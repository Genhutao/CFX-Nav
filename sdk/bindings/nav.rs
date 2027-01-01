//! Route-only CFX Nav bindings. Compile for the same architecture as the
//! native library. A shared borrow keeps map views valid during parallel reads.
use std::ffi::c_void;
use std::ptr::NonNull;
use std::slice;

pub const FOUR_WAY: u32 = 1;
pub const TERRAIN: u32 = 2;
pub const QUERY_ONLY: u32 = 4;
pub const NONE: u32 = u32::MAX;
pub const LIMIT: i32 = -8;
pub const STALE: i32 = -9;
const INVALID: i32 = -1;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Edit {
    pub cell: u32,
    pub value: u32,
}
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ActorMove {
    pub slot: u32,
    pub cell: u32,
}

#[link(name = "cfx_nav")]
unsafe extern "C" {
    fn cfx_nav_version() -> u32;
    fn cfx_nav_create(w: u32, h: u32, flags: u32, side: u32) -> *mut c_void;
    fn cfx_nav_destroy(nav: *mut c_void);
    fn cfx_nav_build(
        nav: *mut c_void,
        tiles: *const u8,
        stride: u32,
        goals: *const u32,
        count: u32,
    ) -> i32;
    fn cfx_nav_patch(nav: *mut c_void, changes: *const Edit, n: u32) -> i32;
    fn cfx_nav_retarget(nav: *mut c_void, goals: *const u32, n: u32) -> i32;
    fn cfx_nav_reserve_updates(nav: *mut c_void, edits: u32, goals: u32) -> i32;
    fn cfx_nav_begin_build(nav: *mut c_void, goals: *const u32, n: u32) -> i32;
    fn cfx_nav_write_tiles(nav: *mut c_void, first: u32, tiles: *const u8, n: u32) -> i32;
    fn cfx_nav_begin_update(
        nav: *mut c_void,
        edits: *const Edit,
        n: u32,
        goals: *const u32,
        k: u32,
    ) -> i32;
    fn cfx_nav_pump(nav: *mut c_void, units: u32) -> i32;
    fn cfx_nav_cancel_update(nav: *mut c_void);
    fn cfx_nav_next_batch(nav: *const c_void, ids: *const u32, n: u32, out: *mut u32) -> i32;
    fn cfx_nav_directions(nav: *const c_void, ids: *const u32, n: u32, out: *mut Point) -> i32;
    fn cfx_nav_next_map(nav: *const c_void) -> *const u32;
    fn cfx_nav_cost_map(nav: *const c_void) -> *const u32;
    fn cfx_nav_direction_map(nav: *const c_void) -> *const u8;
    fn cfx_nav_direction_codes(nav: *const c_void, ids: *const u32, n: u32, out: *mut u8) -> i32;
    fn cfx_nav_update_codes(
        nav: *const c_void,
        moves: *const ActorMove,
        n: u32,
        out: *mut u8,
        slots: u32,
    ) -> i32;
    fn cfx_nav_query_create(max_nodes: u32) -> *mut c_void;
    fn cfx_nav_query_destroy(query: *mut c_void);
    fn cfx_nav_query_begin(nav: *const c_void, query: *mut c_void, start: u32, goal: u32) -> i32;
    fn cfx_nav_query_pump(nav: *const c_void, query: *mut c_void, units: u32) -> i32;
    fn cfx_nav_query_result(
        nav: *const c_void,
        query: *const c_void,
        cells: *mut u32,
        capacity: u32,
        cost: *mut u32,
    ) -> i32;
    fn cfx_nav_find_path(
        nav: *const c_void,
        query: *mut c_void,
        start: u32,
        goal: u32,
        cells: *mut u32,
        capacity: u32,
        cost: *mut u32,
    ) -> i32;
}

fn count(n: usize) -> Result<u32, i32> {
    u32::try_from(n).map_err(|_| INVALID)
}
fn check(rc: i32) -> Result<(), i32> {
    if rc < 0 {
        Err(rc)
    } else {
        Ok(())
    }
}

pub struct Grid {
    ptr: NonNull<c_void>,
    size: usize,
}
pub struct Query(NonNull<c_void>);

// All allocations belong to the native heap. Read-only grid methods have
// no mutable state. Maps cannot change without &mut Grid. No query may be
// borrowed by more than one search at a time.
unsafe impl Send for Grid {}
unsafe impl Sync for Grid {}
unsafe impl Send for Query {}

impl Grid {
    fn create(w: u32, h: u32, flags: u32) -> Result<Self, i32> {
        let size = (w as usize).checked_mul(h as usize).ok_or(INVALID)?;
        if unsafe { cfx_nav_version() } >> 16 != 1 {
            return Err(INVALID);
        }
        let ptr = NonNull::new(unsafe { cfx_nav_create(w, h, flags, 0) }).ok_or(INVALID)?;
        Ok(Self { ptr, size })
    }
    /// Allocate a route grid for a streamed first build, before gameplay.
    pub fn for_loading(w: u32, h: u32, flags: u32, edits: u32, goals: u32) -> Result<Self, i32> {
        let mut grid = Self::create(w, h, flags)?;
        grid.reserve_updates(edits, goals)?;
        Ok(grid)
    }
    /// Tightly packed rows, 0=open for unweighted maps. Inputs are copied.
    /// QUERY_ONLY takes an empty goal slice. Field views are then empty.
    pub fn new(w: u32, h: u32, flags: u32, tiles: &[u8], goals: &[u32]) -> Result<Self, i32> {
        let grid = Self::create(w, h, flags)?;
        if tiles.len() != grid.size || goals.is_empty() != (flags & QUERY_ONLY != 0) {
            return Err(INVALID);
        }
        check(unsafe {
            cfx_nav_build(
                grid.ptr.as_ptr(),
                tiles.as_ptr(),
                w,
                goals.as_ptr(),
                count(goals.len())?,
            )
        })?;
        Ok(grid)
    }
    // A null field on a query-only grid must not reach slice::from_raw_parts.
    // Each non-null view belongs to this immutable grid.
    unsafe fn view<T>(&self, ptr: *const T) -> &[T] {
        if ptr.is_null() {
            &[]
        } else {
            unsafe { slice::from_raw_parts(ptr, self.size) }
        }
    }
    pub fn costs(&self) -> &[u32] {
        unsafe { self.view(cfx_nav_cost_map(self.ptr.as_ptr())) }
    }
    pub fn next_map(&self) -> &[u32] {
        unsafe { self.view(cfx_nav_next_map(self.ptr.as_ptr())) }
    }
    pub fn direction_codes(&self) -> &[u8] {
        unsafe { self.view(cfx_nav_direction_map(self.ptr.as_ptr())) }
    }
    /// Call after each map change to refresh all actor slots.
    pub fn codes(&self, ids: &[u32], out: &mut [u8]) -> Result<(), i32> {
        if out.len() < ids.len() {
            return Err(INVALID);
        }
        check(unsafe {
            cfx_nav_direction_codes(
                self.ptr.as_ptr(),
                ids.as_ptr(),
                count(ids.len())?,
                out.as_mut_ptr(),
            )
        })
    }
    pub fn update_codes(&self, moves: &[ActorMove], out: &mut [u8]) -> Result<(), i32> {
        check(unsafe {
            cfx_nav_update_codes(
                self.ptr.as_ptr(),
                moves.as_ptr(),
                count(moves.len())?,
                out.as_mut_ptr(),
                count(out.len())?,
            )
        })
    }
    pub fn patch(&mut self, changes: &[Edit]) -> Result<(), i32> {
        check(unsafe { cfx_nav_patch(self.ptr.as_ptr(), changes.as_ptr(), count(changes.len())?) })
    }
    pub fn retarget(&mut self, goals: &[u32]) -> Result<(), i32> {
        check(unsafe { cfx_nav_retarget(self.ptr.as_ptr(), goals.as_ptr(), count(goals.len())?) })
    }
    pub fn reserve_updates(&mut self, edits: u32, goals: u32) -> Result<(), i32> {
        check(unsafe { cfx_nav_reserve_updates(self.ptr.as_ptr(), edits, goals) })
    }
    pub fn begin_build(&mut self, goals: &[u32]) -> Result<(), i32> {
        check(unsafe {
            cfx_nav_begin_build(self.ptr.as_ptr(), goals.as_ptr(), count(goals.len())?)
        })
    }
    /// Copy a consecutive chunk. First is the next expected cell ID.
    pub fn write_tiles(&mut self, first: u32, tiles: &[u8]) -> Result<(), i32> {
        check(unsafe {
            cfx_nav_write_tiles(
                self.ptr.as_ptr(),
                first,
                tiles.as_ptr(),
                count(tiles.len())?,
            )
        })
    }
    /// An empty goal slice keeps the current goals.
    pub fn begin_update(&mut self, edits: &[Edit], goals: &[u32]) -> Result<(), i32> {
        check(unsafe {
            cfx_nav_begin_update(
                self.ptr.as_ptr(),
                edits.as_ptr(),
                count(edits.len())?,
                goals.as_ptr(),
                count(goals.len())?,
            )
        })
    }
    pub fn pump(&mut self, units: u32) -> Result<bool, i32> {
        let rc = unsafe { cfx_nav_pump(self.ptr.as_ptr(), units) };
        check(rc)?;
        Ok(rc == 0)
    }
    pub fn cancel_update(&mut self) {
        unsafe { cfx_nav_cancel_update(self.ptr.as_ptr()) }
    }
    pub fn advance(&self, ids: &mut [u32]) -> Result<(), i32> {
        let p = ids.as_mut_ptr();
        check(unsafe { cfx_nav_next_batch(self.ptr.as_ptr(), p, count(ids.len())?, p) })
    }
    pub fn directions(&self, ids: &[u32], out: &mut [Point]) -> Result<(), i32> {
        if out.len() < ids.len() {
            return Err(INVALID);
        }
        check(unsafe {
            cfx_nav_directions(
                self.ptr.as_ptr(),
                ids.as_ptr(),
                count(ids.len())?,
                out.as_mut_ptr(),
            )
        })
    }
}

impl Query {
    pub fn new(max_nodes: u32) -> Result<Self, i32> {
        NonNull::new(unsafe { cfx_nav_query_create(max_nodes) })
            .map(Self)
            .ok_or(INVALID)
    }
    /// Replaces the previous search. The workspace retains no grid pointer.
    pub fn begin(&mut self, grid: &Grid, start: u32, goal: u32) -> Result<(), i32> {
        check(unsafe { cfx_nav_query_begin(grid.ptr.as_ptr(), self.0.as_ptr(), start, goal) })
    }
    /// True when result() is ready. A map change returns Err(STALE).
    pub fn pump(&mut self, grid: &Grid, units: u32) -> Result<bool, i32> {
        let rc = unsafe { cfx_nav_query_pump(grid.ptr.as_ptr(), self.0.as_ptr(), units) };
        check(rc)?;
        Ok(rc == 0)
    }
    pub fn result(&self, grid: &Grid, out: &mut [u32]) -> Result<(usize, u32), i32> {
        let mut cost = NONE;
        let len = unsafe {
            cfx_nav_query_result(
                grid.ptr.as_ptr(),
                self.0.as_ptr(),
                out.as_mut_ptr(),
                count(out.len())?,
                &mut cost,
            )
        };
        check(len)?;
        Ok((len as usize, cost))
    }
    /// Returns (full length, total cost). A short output receives a prefix.
    /// Unreachable returns (0, NONE). A node limit returns Err(LIMIT).
    pub fn find_path(
        &mut self,
        grid: &Grid,
        start: u32,
        destination: u32,
        out: &mut [u32],
    ) -> Result<(usize, u32), i32> {
        let mut cost = NONE;
        let len = unsafe {
            cfx_nav_find_path(
                grid.ptr.as_ptr(),
                self.0.as_ptr(),
                start,
                destination,
                out.as_mut_ptr(),
                count(out.len())?,
                &mut cost,
            )
        };
        check(len)?;
        Ok((len as usize, cost))
    }
}

impl Drop for Grid {
    fn drop(&mut self) {
        unsafe { cfx_nav_destroy(self.ptr.as_ptr()) }
    }
}
impl Drop for Query {
    fn drop(&mut self) {
        unsafe { cfx_nav_query_destroy(self.0.as_ptr()) }
    }
}
