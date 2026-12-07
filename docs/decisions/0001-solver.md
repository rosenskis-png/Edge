# 0001 — Solver: implicit BDF2 on rigid bodies, converged Newton, AD Jacobians, block-sparse LU

**Status:** accepted (Milestone 1). Revised: converged Newton with a line search on the incremental potential replaces the single linearized step (see Consequences).

## Context
The README named small-step XPBD as the first candidate. Before writing any solver, three properties of this problem decided against it:

1. **Snow contact is a distributed force law, not a constraint.** Each contact station's force comes from integrating an elastoplastic pressure law over the ski's cross-section against a snow surface with memory. XPBD needs every interaction phrased as scalar constraints with compliances. A multi-dimensional, history-dependent force law would need a hand-built constraint formulation that stays consistent with the force law. That is exactly where silent inconsistencies creep in.
2. **Damping must be physical, not numerical.** "Damp vs lively" skis is a design goal. The integrator's own damping of the first bending modes (10–40 Hz) has to stay well below real laminate loss factors (damping ratio about 1–4 %). Implicit Euler at 1 ms adds roughly ζ ≈ ωh/2 ≈ 6 % at 20 Hz, which is unacceptable. XPBD shares a similar dissipation profile.
3. **The topology is nearly a tree, with small loops.** Each binding attaches to its ski at toe and heel, which makes a short loop. A block-sparse factorization with a fixed elimination order handles that at linear cost.

## Decision
- **Bodies.** Everything is a rigid body (6 DOF): ski segments, binding bridge, test carriage, and in Milestone 2 the rider segments.
- **The ski is a discrete Cosserat rod.** It is a chain of rigid segments joined by 6-DOF elastic joints. The joint stiffness is the integrated compliance of the real section between segment centres: axial EA, shear κGA, flap EI, edgewise EI, torsion GJ. These are all physical stiffnesses, not penalty parameters.
- **Integrator: implicit BDF2** (second order, L-stable), velocity form, with the Lie-group update for rotations. Small numerical damping at low frequency; stiff axial, shear and contact modes are damped as they should be.
- **Jacobians by forward-mode automatic differentiation.** Each force law is written once, generic over a scalar type, so the tangent can never drift from the force.
- **Linear solve:** block-sparse LU with 6×6 blocks, minimum-degree elimination order computed once per topology, and deterministic tie-breaking.

## Consequences
- **Convergence gate.** Accuracy is first order in Jacobian error and second order in time step. The convergence gate (halve the time step: results unchanged) is the arbiter.
- **Newton: iterate to convergence, never accept a partial step** (revised with the snow contact).
  - The original plan was one linearized Newton step per step (linearly-implicit BDF2). With contact it creates energy: contact onset and the elastic→virgin crossing are kinks in the force, and one linear step across a kink lands on the wrong branch. Measured on the rig: Newton corrections of 30–40 m/s, energy rising every step, then a singular matrix.
  - Now: Newton on the BDF2 momentum residual G, to convergence. A step that does not converge returns `SolveError::NoConvergence`; nothing is silently accepted.
  - **Line search on the incremental potential, not on ‖G‖.** For conservative forces the step equation is the stationarity of Φ(u) = ½(u − û)ᵀM(u − û) + E(x(u)), and G = ∇ᵤΦ exactly. The slope of Φ along the Newton direction d is d·G(u + αd), so the line search needs residuals only:
    - full step if Φ still descends at α = 1, or overshoots its minimum by at most ¼ of the initial slope while ‖G‖₂ falls;
    - otherwise the zero of the slope (Illinois on a sign bracket) to |slope| ≤ ¼ of its initial value (strong Wolfe).
    - If d does not descend Φ (Jacobian not positive definite: rotations, friction, buckling, or the concave kinks a max-of-planes δ_p puts in the snow work), it is regularized: (J + λ·|diag J|)d = −G with λ = 10⁻³, 10⁻², … 10⁴ until d·G < 0. Counted in `StepStats::regularized`. Convergence is still judged on the unregularized correction.
    - Only if that fails does it fall back to backtracking on ‖G‖₂ (`StepStats::non_descent`). Switching merit functions is unsafe: measured 2026-12-07, Newton cycled A → B → A for 40 iterations, B reached by descending Φ and A by descending ‖G‖ along a direction that climbed Φ (0003 e).
    - Why: Φ is convex and C¹ through contact onset and the elastic→virgin kink; ‖G‖ is kinked there. Backtracking on ‖G‖₂ crawled at α ≈ 1/64 for 30+ iterations on glacier snow and failed. A finite-difference probe showed the Jacobian consistent to 10⁻⁴ on every stalled iteration: the stall was the merit function, not the derivative.
  - **Convergence** on the full Newton correction ‖d‖∞ (Newton's estimate of the remaining error, valid whatever step length was taken) or on ‖G‖∞ ≤ 10⁻¹² N·s.
    - The velocity tolerance (10⁻¹² m/s requested) is raised to the round-off floor 64·ε·|x|max/(γh), the velocity whose step moves a position by a few ulps. Measured floor on glacier snow: 1.4·10⁻¹² m/s at |x| ≈ 1 m, independent of stiffness, as predicted.
    - **Large-world consequence:** the floor grows with distance from the origin (10⁻⁹ m/s at 1 km). Positions must be kept local (origin rebasing or per-region frames) before the mountain is large. Flagged for the terrain milestone.
  - Measured on the rig (h = 0.5 ms, 1000 steps through touchdown and settling): at most 12 iterations on soft piste, 22 on glacier.
  - Prerequisite: the force must be consistent with its own Jacobian to round-off. A contact kink located only to the bracket midpoint gave force jumps of ~10⁻³ N under perturbation and stalled Newton at 10⁻⁷ N·s; the root finder now converges to the endpoint (Illinois with a bisection fallback).
- **Damping knobs that are not physics.** None. Material damping is stiffness-proportional, with the laminate loss factor as a construction parameter (the approximation is recorded in `docs/constants.md`).

## Measured properties (core/tests/integrator.rs, bench structure checks)
- **Dispersion of BDF2**, measured on a mass–spring:
  - Frequency error ≈ −(ωh)²/3.
  - Numerical damping ratio ≈ (ωh)³/3.
  - At h = 1 ms:

    | Mode | ζ | Frequency error |
    |---|---|---|
    | First bending of a ski (17 Hz) | 0.03 % (physical: 1.5 %) | −0.4 % |
    | 100 Hz (torsion, 3rd bending) | ≈ 8 % | −13 % |

  - **Consequence:** resolving the 50–150 Hz modes that edge chatter lives in needs h ≈ 0.25–0.5 ms. The convergence gate on the Milestone 1 contact outcomes decides the step. It is not assumed.
- **Momentum.**
  - Linear momentum and each body's spin are conserved to round-off. This follows from the momentum form.
  - The orbital part of total angular momentum (Σ x × p) is integrated by BDF2 like any other quantity. It drifts at O(h²) and converges.
  - **Flagged for Milestone 2 aerials:** if spin control in the air shows visible drift at the chosen step, revisit this (variational integrator for flight phases, or smaller h).
- **Energy.** It never increases. High-frequency content is dissipated as intended, for example the unresolved axial and shear modes of the rod.

## Structural discretization (accepted with the checks above)
- **Layout.** Elements are placed curvature-adaptively. Each is at most `element_length` long (default 9 cm) and turns by at most `max_turn` (default 0.08 rad).
  - **Why:** uniform 9 cm elements gave 3 % error in the shovel's torsion/edgewise coupling. Adaptive layout gives 0.2 % with 33 nodes instead of 21.
  - **Convergence:** both converge at second order to the continuum unit-load solution.
- **Contact geometry.** Stations are interpolated smoothly between nodes (cubic Hermite position, interpolated rotation, exact at rest). This decouples contact resolution from structural resolution, and forces reach the nodes through virtual work.
