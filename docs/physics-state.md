# Physics state interface

Resolve `PhysicsRT_GetStateApi` through dynamic symbol lookup, cast it to
`PhysicsRTGetStateApi`, and request version one. It returns the function table
declared in `PhysicsState.h`. Other versions return null. The table contains its byte size and
version; callers check both before using it. The table is owned by the DLL.

Manager and entity arguments are valid, live handles from the same host process.
Call state-changing operations on the simulation thread while coordinating the
host's world lifecycle. The interface does not expose reconstructed class layouts.

| Operation | Behavior |
| --- | --- |
| `reset_time` | Reset the environment clock and write the supplied smoothed delta in milliseconds |
| `read_baseline` | Read the time factor, movement-check countdown and random seed into the supplied outputs |
| `restore_baseline` | Restore those three values |
| `set_time_factor` | Write the physics time factor directly |
| `read_velocity` | Read optional linear and angular outputs; return zero when no physical object exists |
| `is_sleeping` | Return whether the object's core is calm; return zero when no physical object exists |
| `set_seed`, `read_seed`, `random` | Access IVP's shared random generator |

Clock reset initializes the next step at `1/66` seconds. It does not reconstruct
entities, contacts or controllers, and is not a complete world snapshot. Baseline
outputs must be non-null; either velocity output may be null. Random state is
shared across environments.

## Internal diagnostics

`PHYSICS_RT_ENABLE_DIAGNOSTICS=ON` adds diagnostic sources grouped by core state,
contact and solver operations. The fixed `PhysicsRTCoreSnapshot` transport is
declared in `Diagnostics/PhysicsDiagnostics.h`; its byte size is checked at build
time and when a snapshot is requested.

`PhysicsRT_ReadCore` reads an entity through its manager. The internal
`PhysicsRT_DebugReadCore` entry accepts a core and omits contact temporaries.
Contact temporaries are inspected only at the corresponding solver callback.
Internal function addresses and layout readers belong to the diagnostic build;
their details follow the pinned IVP implementation.

Physics algorithms remain in IVP and the existing host behavior sources.
Diagnostics share address conversion internally and never install observation
hooks or add work to normal simulation callbacks.
