# Verification

`physics_rt_regression_tests` exercises behavior prototypes and ports, timing,
state access and teardown against the local runtime. Windows
shared builds can verify the actual module and its exports with
`physics_rt_module_tests`. IVP checks are registered separately.

The integration preserves the named collision-surface cache, cached
respawn state, parent/world scale handling, multiball shapes, double-anchor
ball joints, contact bounds checks, behavior-ID lookup and explicit resource
ownership. It also preserves the local negative-time-factor guard, buoyancy
strength/idempotence handling, missing-reference guards and profiler units.
World scale is captured once per physicalization and reused while publishing
poses, so rounded rotation matrices cannot feed scale drift into later updates.
Axis lengths within two float epsilons of one are treated as unit scale so
unscaled rotations keep the original physics pose matrix.
The reference's collision-position/normal mistakes and raw behavior pointers
are not imported.

Callback cancellation covers executing callbacks and pending batches. A
callback can clear its own behavior safely; Reset runs after callback execution
has unwound. Object deletion invalidates dependent BB handles, including spring
handles whose IVP anchors have already been destroyed. Continuous-contact
setting changes release the old listener and pending contact records.

The [original-image comparisons](building.md#original-image-comparisons) exercise
numerical kernels and the audited DLL entries. They cover the scenarios listed
in `tests/retail_scenarios.inc`.

The [historical verification summary](https://github.com/doyaGu/physics_RT/blob/81fe77d86609e7436424642c838e81ec6b58e5f4/docs/verification.md)
records release traces and original-image checks for the earlier standalone
build and its IVP revision `c13d969`. Its results apply to that recorded build.
