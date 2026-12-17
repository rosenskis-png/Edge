// Handle registry from world ABI 15d993d. Shared read-only ownership for Brief 6 (cf01b4e).
//! See world/include/edge_world.h for memory and concurrency requirements.
use crate::*;
use std::{
    cell::RefCell,
    collections::HashMap,
    panic::{AssertUnwindSafe, catch_unwind},
    sync::{
        LazyLock, RwLock,
        atomic::{AtomicU64, Ordering},
    },
};
static WORLDS: LazyLock<RwLock<HashMap<u64, Arc<World>>>> = LazyLock::new(Default::default);
static NEXT: AtomicU64 = AtomicU64::new(1);
thread_local! {static ERROR:RefCell<(u64,String)>=const{RefCell::new((0,String::new()))};}
type Outcome<T> = Result<T, (i32, String)>;
fn guard(h: u64, run: impl FnOnce() -> Outcome<()>) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(run));
    let (code, why) = match result {
        Ok(Ok(())) => return 0,
        Ok(Err(e)) => e,
        Err(_) => (5, "panic caught in edge-world".into()),
    };
    let _ = ERROR.try_with(|c| {
        if let Ok(mut a) = c.try_borrow_mut() {
            *a = (h, why)
        }
    });
    code
}
fn get(h: u64) -> Outcome<Arc<World>> {
    WORLDS
        .read()
        .unwrap()
        .get(&h)
        .cloned()
        .ok_or_else(|| (2, "stale world handle".into()))
}
/// Resolve a handle opened by this binary's edge_world_open. The caller
/// owns one immutable lease even if the original handle is later closed.
pub fn acquire(h: u64) -> Result<Arc<World>, String> {
    get(h).map_err(|(_, e)| e)
}
fn check<T>(ptr: *const T, n: usize) -> Outcome<()> {
    if n > 0 && (ptr.is_null() || !ptr.is_aligned() || n > isize::MAX as usize / size_of::<T>()) {
        return Err((1, "invalid pointer or buffer length".into()));
    }
    Ok(())
}
unsafe fn inputs<'a>(p: *const f64, n: usize) -> Outcome<&'a [f64]> {
    let len = n.saturating_mul(2);
    check(p, len)?;
    let a = if n == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(p, len) }
    };
    if a.iter().any(|v| !v.is_finite()) {
        return Err((1, "non-finite coordinates".into()));
    }
    Ok(a)
}
#[repr(C)]
#[derive(Default)]
pub struct EdgeWorldInfo {
    pub schema: u32,
    pub hash: [u8; 32],
    pub reserved: u32,
    pub min_e: f64,
    pub min_n: f64,
    pub max_e: f64,
    pub max_n: f64,
    pub spacing: f64,
    pub obstacles: u64,
    pub relief: u64,
}
#[unsafe(no_mangle)]
pub extern "C" fn edge_world_abi_version() -> i32 {
    catch_unwind(|| 1).unwrap_or(-1)
}
/// # Safety
/// Caller provides a writable span of cap bytes, or zero capacity.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_world_last_error(h: u64, p: *mut u8, cap: usize) -> i32 {
    catch_unwind(|| {
        ERROR.with(|e| {
            let a = e.borrow();
            let s = if a.0 == h { a.1.as_bytes() } else { &[] };
            if check(p, cap).is_err() {
                return -1;
            }
            if cap > 0 {
                let n = s.len().min(cap - 1);
                unsafe {
                    std::ptr::copy_nonoverlapping(s.as_ptr(), p, n);
                    p.add(n).write(0)
                }
            }
            s.len() as i32
        })
    })
    .unwrap_or(-1)
}
/// # Safety
/// The UTF-8 byte span and the writable output handle must not overlap.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_world_open(path: *const u8, len: usize, out: *mut u64) -> i32 {
    guard(0, || {
        check(out, 1)?;
        unsafe { out.write(0) };
        if len == 0 {
            return Err((1, "empty path".into()));
        }
        check(path, len)?;
        let text = std::str::from_utf8(unsafe { std::slice::from_raw_parts(path, len) })
            .map_err(|e| (1, e.to_string()))?;
        let world = World::open(text).map_err(|e| (4, e))?;
        let id = NEXT
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |i| i.checked_add(1))
            .map_err(|_| (2, "handle space exhausted".into()))?;
        WORLDS.write().unwrap().insert(id, Arc::new(world));
        unsafe { out.write(id) };
        Ok(())
    })
}
#[unsafe(no_mangle)]
pub extern "C" fn edge_world_close(h: u64) -> i32 {
    guard(h, || {
        let retired = WORLDS.write().unwrap().remove(&h);
        drop(retired);
        Ok(())
    })
}
/// # Safety
/// out must be writable for a complete EdgeWorldInfo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_world_info(h: u64, out: *mut EdgeWorldInfo) -> i32 {
    guard(h, || {
        check(out, 1)?;
        let w = get(h)?;
        let g = w.grid;
        unsafe {
            out.write(EdgeWorldInfo {
                schema: w.schema,
                hash: w.hash,
                reserved: 0,
                min_e: g.origin[0],
                min_n: g.origin[1],
                max_e: g.origin[0] + (g.nx - 1) as f64 * g.step,
                max_n: g.origin[1] + (g.ny - 1) as f64 * g.step,
                spacing: g.step,
                obstacles: w.objects.count as u64,
                relief: w.features.count as u64,
            })
        };
        Ok(())
    })
}
macro_rules! sample {
    ($fn:ident,$t:ty,$n:expr,$expr:expr) => {
        /// # Safety
        /// Supply nonoverlapping arrays of the lengths specified in edge_world.h.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn $fn(h: u64, xy: *const f64, n: usize, out: *mut $t) -> i32 {
            guard(h, || {
                let w = get(h)?;
                check(out, n.saturating_mul($n))?;
                for (i, v) in unsafe { inputs(xy, n)? }.chunks_exact(2).enumerate() {
                    let row: [$t; $n] = ($expr)(&w, v[0], v[1]);
                    unsafe { std::ptr::copy_nonoverlapping(row.as_ptr(), out.add(i * $n), $n) }
                }
                Ok(())
            })
        }
    };
}
sample!(edge_world_sample_surface, f64, 3, |w: &World, x, y| {
    let (z, a, b) = w.sample(x, y);
    [z, a, b]
});
sample!(edge_world_sample_cover, f64, 1, |w: &World, x, y| [w
    .cover
    .depth(x, y)]);
sample!(edge_world_snow_class, u8, 1, |w: &World, x, y| {
    let k = w.map.class_at(x, y);
    [if w.package_zero { k } else { k - 1 }]
});
macro_rules! near {
    ($name:ident,$ty:ty,$query:ident) => {
        /// # Safety
        /// count is writable. buf is a separate output span for cap records.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn $name(
            h: u64,
            x: f64,
            y: f64,
            r: f64,
            buf: *mut $ty,
            cap: usize,
            count: *mut usize,
        ) -> i32 {
            guard(h, || {
                check(count, 1)?;
                unsafe { count.write(0) };
                if !x.is_finite() || !y.is_finite() || !r.is_finite() || r < 0. {
                    return Err((1, "invalid search disk".into()));
                }
                let w = get(h)?;
                let n = w.$query([x, y], r).count();
                unsafe { count.write(n) };
                if cap < n {
                    return Err((3, "buffer too small".into()));
                }
                check(buf, cap)?;
                for (i, item) in w.$query([x, y], r).enumerate() {
                    unsafe { buf.add(i).write(*item) }
                }
                Ok(())
            })
        }
    };
}
near!(edge_world_obstacles_near, EdgeObstacle, obstacles_near);
near!(edge_world_relief_near, EdgeRelief, relief_near);
#[cfg(test)]
#[test]
fn catches_panic() {
    assert_eq!(guard(0, || panic!("test")), 5);
    assert!(unsafe { edge_world_last_error(0, std::ptr::null_mut(), 0) } > 0)
}
