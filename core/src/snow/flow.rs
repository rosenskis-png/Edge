//! Flowing snow: a thin granular layer moving over the snowpack (sluff).
//!
//! Depth-averaged (Savage–Hutter type) on a local grid in the frame of a
//! reference plane inclined at ζ. x points straight down the fall line, y
//! across it; the depth h and the bed deviation b are measured normal to the
//! plane. See docs/decisions/0004-local-snow-transport.md.
//!
//! Equations (constant density, hydrostatic pressure, basal Coulomb friction):
//!
//! ```text
//!   ∂h/∂t + ∇·(h u) = 0
//!   ∂u/∂t + (u·∇)u  = −g_z ∇(b + h) + (g_x, 0) + f,
//!   |f| ≤ μ g_z, and f = −μ g_z u/|u| while moving
//! ```
//!
//! with g_x = g sin ζ, g_z = g cos ζ. Basal friction is a set-valued law: at
//! rest it supplies any force up to μ g_z per unit mass. A layer within its
//! friction angle is exactly still, as a ski on a slope must be (README,
//! "true static friction").
//!
//! Numerics: staggered conservative scheme (Stelling & Duinmeijer 2003).
//! - Depths live at cell centres, velocities on cell faces.
//! - Mass moves only through face velocities, carried with the upwind depth,
//!   so a layer whose face velocities are zero has exactly zero mass flux. A
//!   collocated Godunov scheme diffuses mass in proportion to depth jumps even
//!   at rest, and a static pile would creep.
//! - Friction is applied as an exact projection: u ← max(0, 1 − Δt μ g_z/|u*|) u*.
//!   Velocity becomes exactly zero whenever the step's driving impulse is
//!   within the yield. The yield is a vector criterion, decided per cell from
//!   the cell's trial velocity (see `step`). Deciding it per face with the
//!   other component interpolated lets one component yield alone, which
//!   creeps forever toward rest without reaching it.
//! - Along-face momentum advection is in the momentum-conservative form of
//!   the same paper, so shocks (sluff piling into a wall) move at the right
//!   speed. Cross advection is first-order upwind.
//! - Mass is updated first with the old velocities, momentum second with
//!   the new depths, so the advection is a convex combination of upwind
//!   velocities and stays bounded at thin fronts.
//!
//! The step is explicit and CFL-limited. Every step reports its Courant number
//! and how many cells needed their outflow scaled to keep the depth
//! non-negative (only happens above the CFL limit). Nothing is clamped
//! silently.

use crate::math::det;

/// What a grid edge does with snow that reaches it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    /// Impermeable, free-slip side wall.
    Wall,
    /// Snow may leave, never enter. Leaving volume is counted in
    /// [`FlowLayer::outflow`].
    Outflow,
}

/// Behaviour of the four grid edges. `up` is the x = 0 edge (upslope), `down`
/// the x = nx·dx edge, `left`/`right` the y = 0 / y = ny·dx edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edges {
    pub up: Edge,
    pub down: Edge,
    pub left: Edge,
    pub right: Edge,
}

impl Edges {
    /// A chute: walls on three sides, open at the bottom.
    pub const CHUTE: Edges = Edges { up: Edge::Wall, down: Edge::Outflow, left: Edge::Wall, right: Edge::Wall };
    /// Open on all sides.
    pub const OPEN: Edges = Edges { up: Edge::Outflow, down: Edge::Outflow, left: Edge::Outflow, right: Edge::Outflow };
}

/// Diagnostics of one step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepReport {
    /// max over faces of (|u| + √(g_z h))·Δt/Δx after the step.
    pub courant: f64,
    /// Cells whose outgoing fluxes exceeded their content and were scaled,
    /// plus faces whose incoming momentum exceeded their control volume.
    /// Non-zero means the step was too large; results are then not trusted.
    pub limited: usize,
}

/// A depth-averaged flowing snow layer on an nx × ny grid of square cells.
#[derive(Clone, Debug, PartialEq)]
pub struct FlowLayer {
    nx: usize,
    ny: usize,
    dx: f64,
    gx: f64,
    gz: f64,
    mu: f64,
    edges: Edges,
    /// Cell depths (m), index j·nx + i.
    h: Vec<f64>,
    /// Bed deviation from the reference plane (m), index j·nx + i.
    b: Vec<f64>,
    /// x-face velocities (m/s), index j·(nx+1) + i; face i separates cells i−1 and i.
    u: Vec<f64>,
    /// y-face velocities (m/s), index j·nx + i; face j separates cells j−1 and j.
    v: Vec<f64>,
    outflow: f64,
    time: f64,
    // Scratch buffers, kept to avoid allocating every step.
    us: Vec<f64>,
    vs: Vec<f64>,
    fx: Vec<f64>,
    fy: Vec<f64>,
    out: Vec<f64>,
}

impl FlowLayer {
    /// An empty layer. `slope` is ζ (rad), `mu` the basal Coulomb friction
    /// coefficient, `g` the gravitational acceleration.
    pub fn new(nx: usize, ny: usize, dx: f64, slope: f64, mu: f64, g: f64, edges: Edges) -> Self {
        assert!(nx >= 2 && ny >= 1 && dx > 0.0 && mu >= 0.0 && g > 0.0);
        let nc = nx * ny;
        Self {
            nx,
            ny,
            dx,
            gx: g * det::sin(slope),
            gz: g * det::cos(slope),
            mu,
            edges,
            h: vec![0.0; nc],
            b: vec![0.0; nc],
            u: vec![0.0; (nx + 1) * ny],
            v: vec![0.0; nx * (ny + 1)],
            outflow: 0.0,
            time: 0.0,
            us: vec![0.0; (nx + 1) * ny],
            vs: vec![0.0; nx * (ny + 1)],
            fx: vec![0.0; (nx + 1) * ny],
            fy: vec![0.0; nx * (ny + 1)],
            out: vec![0.0; nc],
        }
    }

    pub fn nx(&self) -> usize {
        self.nx
    }
    pub fn ny(&self) -> usize {
        self.ny
    }
    pub fn dx(&self) -> f64 {
        self.dx
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    /// Down-slope and slope-normal gravity components (g_x, g_z).
    pub fn gravity(&self) -> (f64, f64) {
        (self.gx, self.gz)
    }
    pub fn mu(&self) -> f64 {
        self.mu
    }

    #[inline]
    fn c(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }
    #[inline]
    fn fu(&self, i: usize, j: usize) -> usize {
        j * (self.nx + 1) + i
    }
    #[inline]
    fn fv(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }

    pub fn h(&self, i: usize, j: usize) -> f64 {
        self.h[self.c(i, j)]
    }
    pub fn set_h(&mut self, i: usize, j: usize, h: f64) {
        assert!(h >= 0.0);
        let k = self.c(i, j);
        self.h[k] = h;
    }
    pub fn set_bed(&mut self, i: usize, j: usize, b: f64) {
        let k = self.c(i, j);
        self.b[k] = b;
    }
    /// Velocity on x-face (i, j), i ∈ 0..=nx.
    pub fn u(&self, i: usize, j: usize) -> f64 {
        self.u[self.fu(i, j)]
    }
    /// Velocity on y-face (i, j), j ∈ 0..=ny.
    pub fn v(&self, i: usize, j: usize) -> f64 {
        self.v[self.fv(i, j)]
    }
    /// All cell depths, index j·nx + i.
    pub fn depths(&self) -> &[f64] {
        &self.h
    }
    /// Volume in the grid (m³).
    pub fn volume(&self) -> f64 {
        self.h.iter().sum::<f64>() * self.dx * self.dx
    }
    /// Volume that has left through open edges (m³).
    pub fn outflow(&self) -> f64 {
        self.outflow
    }
    /// Every face velocity is exactly zero.
    pub fn at_rest(&self) -> bool {
        self.u.iter().all(|&x| x == 0.0) && self.v.iter().all(|&x| x == 0.0)
    }
    /// Largest stable step for the current state at Courant number `cfl`.
    pub fn stable_dt(&self, cfl: f64) -> f64 {
        let hmax = self.h.iter().fold(0.0f64, |a, &x| a.max(x));
        let umax = self.u.iter().chain(self.v.iter()).fold(0.0f64, |a, &x| a.max(x.abs()));
        let s = umax + (self.gz * hmax).sqrt();
        if s > 0.0 { cfl * self.dx / s } else { f64::INFINITY }
    }

    /// Depths on either side of x-face (i, j). A missing side (grid edge) is
    /// a ghost copy of the existing cell: zero surface gradient.
    #[inline]
    fn x_sides(&self, i: usize, j: usize) -> (usize, usize) {
        let l = if i == 0 { 0 } else { i - 1 };
        let r = if i == self.nx { self.nx - 1 } else { i };
        (self.c(l, j), self.c(r, j))
    }
    #[inline]
    fn y_sides(&self, i: usize, j: usize) -> (usize, usize) {
        let l = if j == 0 { 0 } else { j - 1 };
        let r = if j == self.ny { self.ny - 1 } else { j };
        (self.c(i, l), self.c(i, r))
    }
    /// Is x-face i on an edge, and what kind? Returns the allowed sign of
    /// velocity on an outflow face (−1 upslope edge, +1 downslope edge).
    #[inline]
    fn x_edge(&self, i: usize) -> Option<(Edge, f64)> {
        if i == 0 {
            Some((self.edges.up, -1.0))
        } else if i == self.nx {
            Some((self.edges.down, 1.0))
        } else {
            None
        }
    }
    #[inline]
    fn y_edge(&self, j: usize) -> Option<(Edge, f64)> {
        if j == 0 {
            Some((self.edges.left, -1.0))
        } else if j == self.ny {
            Some((self.edges.right, 1.0))
        } else {
            None
        }
    }

    /// A predicted face velocity, or zero if it could move no snow: it points
    /// into the grid through an outflow edge, or away from a dry cell. Zeroed
    /// before the friction projection, so a face that cannot move does not
    /// lend speed to its neighbours' friction magnitude.
    #[inline]
    fn admissible(&self, w: f64, edge: Option<(Edge, f64)>, l: usize, r: usize) -> f64 {
        if let Some((Edge::Outflow, sign)) = edge
            && w * sign < 0.0
        {
            return 0.0;
        }
        if self.donor(w, l, r) == 0.0 { 0.0 } else { w }
    }

    /// Upwind (donor) depth for a face velocity w between cells l and r.
    #[inline]
    fn donor(&self, w: f64, l: usize, r: usize) -> f64 {
        if w > 0.0 {
            self.h[l]
        } else if w < 0.0 {
            self.h[r]
        } else {
            0.0
        }
    }

    /// Advance by `dt` (s).
    ///
    /// Forward–backward order: mass first with the old velocities, then
    /// momentum with the new depths. The along-face advection is then a
    /// convex combination of upwind velocities, weighted by the mass entering
    /// the face's control volume (Stelling & Duinmeijer 2003), so a thin front
    /// cannot be given more speed than the snow arriving behind it has.
    pub fn step(&mut self, dt: f64) -> StepReport {
        assert!(dt > 0.0);
        let (nx, ny, dx) = (self.nx, self.ny, self.dx);
        let rr = dt / dx;
        let mut limited = 0;

        // 1. Mass: upwind fluxes (in depth units, h_up·u·Δt/Δx) with the old
        //    velocities, scaled per donor cell if they would empty it below
        //    zero (only above the CFL limit; counted).
        self.out.iter_mut().for_each(|x| *x = 0.0);
        for j in 0..ny {
            for i in 0..=nx {
                let k = self.fu(i, j);
                let (l, r) = self.x_sides(i, j);
                let w = self.u[k];
                let f = self.donor(w, l, r) * w * rr;
                self.fx[k] = f;
                if f > 0.0 {
                    self.out[l] += f;
                } else if f < 0.0 {
                    self.out[r] -= f;
                }
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                let k = self.fv(i, j);
                let (l, r) = self.y_sides(i, j);
                let w = self.v[k];
                let f = self.donor(w, l, r) * w * rr;
                self.fy[k] = f;
                if f > 0.0 {
                    self.out[l] += f;
                } else if f < 0.0 {
                    self.out[r] -= f;
                }
            }
        }
        for c in 0..nx * ny {
            // out[c] becomes the scale factor for the cell's outgoing fluxes.
            if self.out[c] > self.h[c] {
                limited += 1;
                self.out[c] = self.h[c] / self.out[c];
            } else {
                self.out[c] = 1.0;
            }
        }
        for j in 0..ny {
            for i in 0..=nx {
                let k = self.fu(i, j);
                let (l, r) = self.x_sides(i, j);
                let f = self.fx[k];
                self.fx[k] = if f > 0.0 { f * self.out[l] } else { f * self.out[r] };
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                let k = self.fv(i, j);
                let (l, r) = self.y_sides(i, j);
                let f = self.fy[k];
                self.fy[k] = if f > 0.0 { f * self.out[l] } else { f * self.out[r] };
            }
        }
        // h ← h − outgoing + incoming, summed separately so a cell that is not
        // limited never rounds below zero. The max only absorbs the last-bit
        // rounding of a limited cell's scaled outflow. Inward flux through an
        // edge face is zero by construction, so outward flux there has left.
        let mut left = 0.0;
        for j in 0..ny {
            for i in 0..nx {
                let (fw, fe) = (self.fx[self.fu(i, j)], self.fx[self.fu(i + 1, j)]);
                let (fs, fn_) = (self.fy[self.fv(i, j)], self.fy[self.fv(i, j + 1)]);
                let outgoing = (-fw).max(0.0) + fe.max(0.0) + (-fs).max(0.0) + fn_.max(0.0);
                let incoming = fw.max(0.0) + (-fe).max(0.0) + fs.max(0.0) + (-fn_).max(0.0);
                if i == 0 {
                    left += (-fw).max(0.0);
                }
                if i + 1 == nx {
                    left += fe.max(0.0);
                }
                if j == 0 {
                    left += (-fs).max(0.0);
                }
                if j + 1 == ny {
                    left += fn_.max(0.0);
                }
                let k = self.c(i, j);
                self.h[k] = (self.h[k] - outgoing).max(0.0) + incoming;
            }
        }
        self.outflow += left * dx * dx;

        // 2. Momentum predictor with the new depths: advection, surface
        //    gradient, gravity.
        for j in 0..ny {
            for i in 0..=nx {
                let k = self.fu(i, j);
                let (l, r) = self.x_sides(i, j);
                let wall = matches!(self.x_edge(i), Some((Edge::Wall, _)));
                if wall || (self.h[l] == 0.0 && self.h[r] == 0.0) {
                    self.us[k] = 0.0;
                    continue;
                }
                let u0 = self.u[k];
                let (im, ip) = (i.saturating_sub(1), (i + 1).min(nx));
                // Along x: mass entering the face's control volume from either
                // side brings its upwind velocity.
                let fl = 0.5 * (self.fx[self.fu(im, j)] + self.fx[k]);
                let fr = 0.5 * (self.fx[k] + self.fx[self.fu(ip, j)]);
                let hbar = 0.5 * (self.h[l] + self.h[r]);
                let (wl, wr) = (fl.max(0.0) / hbar, (-fr).max(0.0) / hbar);
                if wl + wr > 1.0 {
                    limited += 1;
                }
                let s = (wl + wr).max(1.0);
                let mut w = u0 + (wl * (self.u[self.fu(im, j)] - u0) + wr * (self.u[self.fu(ip, j)] - u0)) / s;
                // Across: first-order upwind with v averaged to the face.
                let (cl, cr) = (i.saturating_sub(1), i.min(nx - 1));
                let vbar = 0.25 * (self.v[self.fv(cl, j)] + self.v[self.fv(cl, j + 1)] + self.v[self.fv(cr, j)] + self.v[self.fv(cr, j + 1)]);
                if vbar > 0.0 {
                    w -= rr * vbar * (u0 - self.u[self.fu(i, j.saturating_sub(1))]);
                } else if vbar < 0.0 {
                    w -= rr * vbar * (self.u[self.fu(i, (j + 1).min(ny - 1))] - u0);
                }
                let grad = if l == r { 0.0 } else { (self.b[r] + self.h[r] - self.b[l] - self.h[l]) / dx };
                self.us[k] = self.admissible(w - dt * self.gz * grad + dt * self.gx, self.x_edge(i), l, r);
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                let k = self.fv(i, j);
                let (l, r) = self.y_sides(i, j);
                let wall = matches!(self.y_edge(j), Some((Edge::Wall, _)));
                if wall || (self.h[l] == 0.0 && self.h[r] == 0.0) {
                    self.vs[k] = 0.0;
                    continue;
                }
                let v0 = self.v[k];
                let (jm, jp) = (j.saturating_sub(1), (j + 1).min(ny));
                let fl = 0.5 * (self.fy[self.fv(i, jm)] + self.fy[k]);
                let fr = 0.5 * (self.fy[k] + self.fy[self.fv(i, jp)]);
                let hbar = 0.5 * (self.h[l] + self.h[r]);
                let (wl, wr) = (fl.max(0.0) / hbar, (-fr).max(0.0) / hbar);
                if wl + wr > 1.0 {
                    limited += 1;
                }
                let s = (wl + wr).max(1.0);
                let mut w = v0 + (wl * (self.v[self.fv(i, jm)] - v0) + wr * (self.v[self.fv(i, jp)] - v0)) / s;
                let (cl, cr) = (j.saturating_sub(1), j.min(ny - 1));
                let ubar = 0.25 * (self.u[self.fu(i, cl)] + self.u[self.fu(i + 1, cl)] + self.u[self.fu(i, cr)] + self.u[self.fu(i + 1, cr)]);
                if ubar > 0.0 {
                    w -= rr * ubar * (v0 - self.v[self.fv(i.saturating_sub(1), j)]);
                } else if ubar < 0.0 {
                    w -= rr * ubar * (self.v[self.fv((i + 1).min(nx - 1), j)] - v0);
                }
                let grad = if l == r { 0.0 } else { (self.b[r] + self.h[r] - self.b[l] - self.h[l]) / dx };
                self.vs[k] = self.admissible(w - dt * self.gz * grad, self.y_edge(j), l, r);
            }
        }

        // 3. Coulomb friction. The yield is a vector criterion, so it is
        //    decided per cell from the cell's trial velocity (the average of
        //    its face predictors): φ_c = max(0, 1 − Δt μ g_z/|T_c|). A face
        //    takes the larger φ of its two cells. Every face of a yielding cell
        //    moves, so both velocity components yield together; a cell within
        //    its yield holds all its faces exactly still unless a neighbour
        //    yields. Exact for locally uniform states (u ← u* − Δt μ g_z û*).
        let fr = dt * self.mu * self.gz;
        for j in 0..ny {
            for i in 0..nx {
                let tx = 0.5 * (self.us[self.fu(i, j)] + self.us[self.fu(i + 1, j)]);
                let ty = 0.5 * (self.vs[self.fv(i, j)] + self.vs[self.fv(i, j + 1)]);
                let t = (tx * tx + ty * ty).sqrt();
                let k = self.c(i, j);
                self.out[k] = if t <= fr { 0.0 } else { 1.0 - fr / t };
            }
        }
        for j in 0..ny {
            for i in 0..=nx {
                let k = self.fu(i, j);
                let (l, r) = self.x_sides(i, j);
                self.u[k] = self.us[k] * self.out[l].max(self.out[r]);
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                let k = self.fv(i, j);
                let (l, r) = self.y_sides(i, j);
                self.v[k] = self.vs[k] * self.out[l].max(self.out[r]);
            }
        }
        self.time += dt;

        let mut courant = 0.0f64;
        for j in 0..ny {
            for i in 0..=nx {
                let (l, r) = self.x_sides(i, j);
                let s = self.u[self.fu(i, j)].abs() + (self.gz * self.h[l].max(self.h[r])).sqrt();
                courant = courant.max(s * rr);
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                let (l, r) = self.y_sides(i, j);
                let s = self.v[self.fv(i, j)].abs() + (self.gz * self.h[l].max(self.h[r])).sqrt();
                courant = courant.max(s * rr);
            }
        }
        StepReport { courant, limited }
    }
}
