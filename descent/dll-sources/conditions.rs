// Inserted into the private desktop bridge build, outside the validated contact law.
// The course owns the x,s transform. The material field is immutable per worker.
// One world-space sample at the carriage before every 1/750 second tick.
const COLS: usize = 3457;
const ROWS: usize = 3841;
const STRIDE: usize = 3;
const BYTES: usize = COLS * ROWS * STRIDE;
thread_local! {
    static COVER: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

/// # Safety
/// Provide the entire readable, packed Granite cover for this call.
/// Called on the solver's owner thread only, before creating a course.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn edge_granite_cover(bytes: *const u8, len: usize) -> i32 {
    if bytes.is_null() || len != BYTES { return BAD; }
    catch_unwind(|| {
        if SLOT.with(|s| s.borrow().is_some()) { return OWNER; }
        // SAFETY: caller supplies BYTES readable bytes. No pointer escapes this call.
        let src = unsafe { std::slice::from_raw_parts(bytes, len) };
        COVER.with(|c| *c.borrow_mut() = src.to_vec());
        0
    }).unwrap_or(PANIC)
}

fn sample_cover(p: &[u8], x: f64, s: f64) -> [f64; 3] {
    let x = (x + 1728.).clamp(0., (COLS-1) as f64);
    let s = (s + 168.96).clamp(0., (ROWS-1) as f64);
    let i = (x as usize).min(COLS-2);
    let j = (s as usize).min(ROWS-2);
    let (u,v) = (x-i as f64,s-j as f64);
    let a = (j*COLS+i)*STRIDE;
    let b = a+COLS*STRIDE;
    std::array::from_fn(|k| {
        let lerp = |m: usize| (1.-u)*p[m+k] as f64 + u*p[m+k+STRIDE] as f64;
        ((1.-v)*lerp(a)+v*lerp(b))/255.
    })
}

fn conditions(run: &mut Run, pos: (f64,f64)) {
    use edge_core::snow::{MU_STATIC, MU_KINETIC};
    COVER.with(|c| {
        let p = c.borrow();
        if p.is_empty() { return; }
        let [fresh,ice,moguls] = sample_cover(&p,pos.0,pos.1);
        // Gameplay values, not laboratory measurements. The underlying single
        // column law, friction solver, cutting forces and ski remain unchanged.
        // The onset returns to 1500 Pa on untouched machine-prepared snow.
        let soft = fresh*(1.-moguls*0.74)*(1.-ice);
        let pack = &mut run.sim.world.snow.pack;
        pack.onset = 1500.*(1. - 0.32*soft + 1.65*ice + 0.16*moguls);
        pack.mu_static = MU_STATIC*(1. + 0.12*soft - 0.42*ice);
        pack.mu_kinetic = MU_KINETIC*(1. + 0.26*soft - 0.32*ice);
    });
}

#[cfg(test)]
mod cover_tests {
    use super::*;
    #[test]
    fn sampling_and_ownership() {
        let mut field = vec![0u8; BYTES];
        field[0]=255; field[4]=255;
        field[COLS*STRIDE+2]=255; field[BYTES-1]=255;
        assert_eq!(sample_cover(&field,-1728.,-168.96),[1.,0.,0.]);
        assert_eq!(sample_cover(&field,-1727.5,-168.46),[0.25,0.25,0.25]);
        assert_eq!(sample_cover(&field,3000.,4000.),[0.,0.,1.]);
        assert_eq!(unsafe {edge_granite_cover(field.as_ptr(),BYTES-1)},BAD);
        assert_eq!(unsafe {edge_granite_cover(field.as_ptr(),BYTES)},0);
        field[0]=0;
        COVER.with(|c| assert_eq!(c.borrow()[0],255));
    }
}
