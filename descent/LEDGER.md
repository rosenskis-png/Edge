# Cottonwood world presentation

## Visual only

- Groom corduroy remains visible in Unreal. The read-only package query still returns kind 1 so the renderer has the same groove orientation. Regional physics skips those records and retains tracks. Decision 0025 measured negligible effects from set corduroy on piste snow. Frozen corduroy needs a finite-patch core representation before it can be enabled.
- Far mesh offsets for objects are presentation-only. Physics reads absolute ENU coordinates and retains the original stable IDs.

## Runtime draft, 2026-12-17

Brief 6b at 4995f02 uses the interim internal follower in HANDOFF item 15, the revised dissipative stop, smooth mount bands, two additional short step levels and the fall policy from main 75f08f5. Maximum subdivision depth on failed solves is eight. The package shares one snow-covered slope bound. The solver receives a local view of compact old-track footprints during a step. The full roster is retained between steps. [The review](SIM-6B-REVIEW.md) records the tests and remaining failures. Unreal continues to use its existing path.
