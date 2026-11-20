# Physics state interface

Resolve `PhysicsRT_GetStateApi` through dynamic symbol lookup, cast it to
`PhysicsRTGetStateApi`, and request version 1. The table
in `PhysicsState.h` is owned by the module; check `size` and `version` before
using it. Unsupported versions return null. The table uses native pointer
width and the platform calling convention declared in that header.

Manager/entity arguments must be live handles from the same host. Perform
state changes on the simulation thread, outside callbacks that may destroy the
world. The interface does not expose reconstructed class layouts.

| Operation | Semantics |
| --- | --- |
| `reset_time` | Reset base/current/last PSI to zero, next PSI to `1/66` seconds, and directly write smoothed delta in milliseconds |
| `read_baseline`, `restore_baseline` | Read/restore the raw time factor, movement-check countdown and shared random seed |
| `set_time_factor` | Write the raw internal time factor; unlike the Globals BB setter it does not multiply by `0.001` |
| `read_velocity` | Include pending linear/angular impulses; either output may be null; return zero for an unphysicalized entity |
| `is_sleeping` | Report a calm core; return zero for an unphysicalized entity |
| `set_seed`, `read_seed`, `random` | Access IVP's shared random generator |

Clock/baseline restoration does not reconstruct bodies, controllers or contacts
and is not a complete world snapshot. Baseline output pointers must be non-null.
Internal diagnostic transports and raw solver addresses are specific to the
pinned IVP implementation and are excluded from the release interface.
