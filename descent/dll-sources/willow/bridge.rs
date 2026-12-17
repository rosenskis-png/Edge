//! Native v1. A run belongs to its creating thread. Tokens are never pointers.
//! Each successful step publishes exactly one complete native frame.
use super::{Run,SIZE};
use std::{cell::RefCell, panic::{catch_unwind,AssertUnwindSafe}, sync::atomic::{AtomicU64,Ordering}};

type Start = fn() -> Result<Run, String>;
struct Slot { token:u64, run:Option<Run>, start: Start }
thread_local! { static SLOT: RefCell<Option<Slot>> = const { RefCell::new(None) }; }
static NEXT: AtomicU64=AtomicU64::new(1);
const BAD:i32=1;
const OWNER:i32=2;
const FAILED:i32=3;
const PANIC:i32=4;

#[unsafe(no_mangle)]
pub extern "C" fn edge_v1_create() -> u64 {
    create(Run::start)
}

#[unsafe(no_mangle)]
pub extern "C" fn edge_v1_create_willow() -> u64 {
    create(Run::willow)
}

fn create(start: Start) -> u64 {
    catch_unwind(|| SLOT.with(|cell| {
        let mut slot=cell.borrow_mut();
        if slot.is_some(){return 0}
        let Ok(run)=start() else {return 0};
        let Ok(token)=NEXT.try_update(Ordering::Relaxed,Ordering::Relaxed,|v|v.checked_add(1)) else {return 0};
        *slot=Some(Slot{token,run:Some(run),start});
        token
    })).unwrap_or(0)
}

fn access(token:u64, f:impl FnOnce(&mut Option<Slot>)->i32)->i32 {
    catch_unwind(AssertUnwindSafe(|| SLOT.with(|cell| {
        let mut slot=cell.borrow_mut();
        if slot.as_ref().map(|s|s.token)!=Some(token){return OWNER}
        f(&mut slot)
    }))).unwrap_or(PANIC)
}

#[unsafe(no_mangle)]
pub extern "C" fn edge_v1_destroy(token:u64)->i32 {
    access(token,|slot| { *slot=None; 0 })
}

#[unsafe(no_mangle)]
pub extern "C" fn edge_v1_reset(token:u64)->i32 {
    access(token,|slot| {
        let Ok(run)=(slot.as_ref().unwrap().start)() else {return FAILED};
        slot.as_mut().unwrap().run=Some(run);
        0
    })
}

/// # Safety
/// out must point to len writable, aligned doubles with exclusive access.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_v1_step(token:u64,edge:f64,pivot:f64,stance:f64,out:*mut f64,len:usize)->i32 {
    if out.is_null() || !out.is_aligned() || len!=SIZE ||
        [edge,pivot,stance].iter().any(|x|!(-1.0..=1.0).contains(x)) {return BAD}
    access(token,|slot| {
        let slot=slot.as_mut().unwrap();
        // A failed or unwound solve stays unavailable until an explicit reset.
        let Some(mut run)=slot.run.take() else {return FAILED};
        if run.tick(1,edge,pivot,stance).is_err() || !run.frame.iter().all(|x|x.is_finite()) {return FAILED}
        // SAFETY: caller provides exclusive output storage per the v1 contract.
        unsafe {std::ptr::copy_nonoverlapping(run.frame.as_ptr(),out,SIZE)}
        slot.run=Some(run);
        0
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn willow_reset_keeps_the_selected_course() {
        let id = edge_v1_create_willow();
        assert_ne!(id, 0);
        let first = || {
            let mut a = [0.; SIZE];
            // SAFETY: local writable fixed-size output frame.
            assert_eq!(unsafe { edge_v1_step(id, 0., 0., 0., a.as_mut_ptr(), SIZE) }, 0);
            assert!((a[8]-5.65).abs()<0.03 && (a[9]+32.).abs()<0.1);
            a.map(f64::to_bits)
        };
        let pose = first();
        assert_eq!(edge_v1_reset(id), 0);
        assert_eq!(first(), pose);
        assert_eq!(edge_v1_destroy(id), 0);
    }
    #[test]
    fn lifecycle_and_replay(){
        let id=edge_v1_create();
        assert_ne!(id,0);
        assert_eq!(edge_v1_create(),0);
        assert_eq!(std::thread::spawn(move||edge_v1_destroy(id)).join().unwrap(),OWNER);
        let mut a=[-7.;SIZE];
        unsafe {
            for x in [f64::NAN,f64::INFINITY,1.01,-1.01] {
                assert_eq!(edge_v1_step(id,x,0.,0.,a.as_mut_ptr(),SIZE),BAD);
            }
            assert_eq!(edge_v1_step(id,0.,0.,0.,a.as_mut_ptr(),SIZE-1),BAD);
            assert_eq!(edge_v1_step(id,0.,0.,0.,std::ptr::null_mut(),SIZE),BAD);
        }
        assert_eq!(a,[-7.;SIZE]);
        let mut reference=Run::start().unwrap();
        let input:Vec<_>=(0..240).map(|i|if i<120 {(1.,0.,0.25)} else {(-0.6,0.3,-0.2)}).collect();
        let mut recorded=Vec::new();
        for &(e,p,s) in &input {
            reference.tick(1,e,p,s).unwrap();
            assert_eq!(unsafe{edge_v1_step(id,e,p,s,a.as_mut_ptr(),SIZE)},0);
            assert_eq!(a.map(f64::to_bits),reference.frame.map(f64::to_bits));
            recorded.push(a);
        }
        assert_eq!(edge_v1_reset(id),0);
        for ((e,p,s),expected) in input.into_iter().zip(recorded){
            assert_eq!(unsafe{edge_v1_step(id,e,p,s,a.as_mut_ptr(),SIZE)},0);
            assert_eq!(a.map(f64::to_bits),expected.map(f64::to_bits));
        }
        assert_eq!(edge_v1_destroy(id),0);
        assert_eq!(edge_v1_destroy(id),OWNER);
        assert_eq!(edge_v1_reset(id),OWNER);
    }
}
