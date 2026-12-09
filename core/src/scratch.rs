//! Per-thread reusable buffers for passes that run every Newton iteration.
//!
//! A [`Buf`] is an empty `Vec` that keeps the capacity it had when it was
//! last given back on this thread, so in steady state such a pass
//! allocates nothing. Allocations in the element passes contended on the
//! allocator's locks across the pool's threads (2026-12-09: a sixth of the
//! samples of the 45 m/s carve on 4 threads were in the allocator).
//!
//! A `Buf` returns to the pool of the thread that drops it, so it must be
//! dropped where it was taken: keep it local to one call, never in a value
//! that outlives the call or crosses threads.

use std::any::Any;
use std::cell::RefCell;
use std::ops::{Deref, DerefMut};

thread_local! {
    static POOL: RefCell<Vec<Box<dyn Any>>> = const { RefCell::new(Vec::new()) };
}

/// An empty `Vec<X>` from this thread's pool (or one of a given length,
/// [`Buf::take_len`]); back to it on drop.
// Boxed: the pool holds it as `Box<dyn Any>`, without a second box.
#[allow(clippy::box_collection)]
pub(crate) struct Buf<X: 'static>(Option<Box<Vec<X>>>);

impl<X: 'static> Buf<X> {
    pub(crate) fn take() -> Self {
        let mut b = Self::take_any();
        b.clear();
        b
    }
    /// A buffer from the pool as its last user left it.
    fn take_any() -> Self {
        let v = POOL.with(|p| {
            let mut p = p.borrow_mut();
            let i = p.iter().rposition(|b| b.is::<Vec<X>>())?;
            p.swap_remove(i).downcast::<Vec<X>>().ok()
        });
        Buf(Some(v.unwrap_or_default()))
    }
    /// `n` entries, each as the buffer's last user left it, or `x` past
    /// its length: for a caller that writes an entry before it reads it,
    /// so that a large buffer of which a pass touches a part is not filled
    /// every time.
    pub(crate) fn take_len(n: usize, x: X) -> Self
    where
        X: Clone,
    {
        let mut b = Self::take_any();
        b.resize(n, x);
        b
    }
    /// `n` copies of `x`.
    pub(crate) fn filled(n: usize, x: X) -> Self
    where
        X: Clone,
    {
        let mut b = Self::take();
        b.resize(n, x);
        b
    }
}

impl<X: 'static> Deref for Buf<X> {
    type Target = Vec<X>;
    fn deref(&self) -> &Vec<X> {
        self.0.as_ref().expect("buffer")
    }
}

impl<X: 'static> DerefMut for Buf<X> {
    fn deref_mut(&mut self) -> &mut Vec<X> {
        self.0.as_mut().expect("buffer")
    }
}

impl<X: 'static> Drop for Buf<X> {
    fn drop(&mut self) {
        if let Some(mut v) = self.0.take() {
            // Entries that own nothing stay, for `take_len` (`take` clears).
            if std::mem::needs_drop::<X>() {
                v.clear();
            }
            // During thread teardown the pool may be gone: then just free.
            let _ = POOL.try_with(|p| p.borrow_mut().push(v));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_buffer_comes_back_empty_with_its_capacity() {
        let cap = {
            let mut b = Buf::<u64>::take();
            b.extend(0..1000);
            b.capacity()
        };
        let b = Buf::<u64>::take();
        assert!(b.is_empty());
        assert_eq!(b.capacity(), cap);
        let c = Buf::<u64>::filled(3, 7);
        assert_eq!(&c[..], &[7, 7, 7]);
    }
}
