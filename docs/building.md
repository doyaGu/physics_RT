# Building and checks

The host DLL targets Windows x86 and requires Virtools SDK 2.1. The IVP revision
is pinned by the submodule reference. Its original Ipion hull builder is selected
explicitly; cached configurations cannot substitute the newer reentrant builder.

The host state interface uses C++98-compatible declarations. Diagnostics and
differential tests declare their C++11 requirements on their own targets.

## Configurations

| Configuration | Extended arithmetic | Diagnostics | Differential tests |
| --- | --- | --- | --- |
| Release | On | Off | Off |
| Diagnostic comparison | On | On | On |
| Ordinary arithmetic | Off | Off | Off |

The options are `IVP_ENABLE_X87_EMULATION`, `PHYSICS_RT_ENABLE_DIAGNOSTICS` and
`PHYSICS_RT_BUILD_PARITY_TESTS`. Differential tests require diagnostics explicitly.
The numerical option selects evaluation precision and memory writes independently
of the restored collision and simulation algorithms.

The public release exports the three plugin entry points and
`PhysicsRT_GetStateApi`. Diagnostic builds additionally export core snapshots,
solver addresses and layout readers. Enabling diagnostics does not install hooks.

## Core checks

Configure with `-DIVP_BUILD_TESTS=ON`, build, then run:

```powershell
ctest --test-dir build -C Release --output-on-failure --no-tests=error
```

The build workflow checks release, diagnostic and ordinary configurations. Core
checks do not require the game runtime or an original DLL.

## Original-image comparisons

Set diagnostics and differential tests to `ON`. Configure
`PHYSICS_RT_RETAIL_DLL` and `PHYSICS_RT_RETAIL_BIN` to the original DLL and dependency
directory in the audited installed runtime. The harness verifies the original
image hash before calling its audited functions.

The 107 scenarios share one registry for executable dispatch and CTest. Source
files follow mathematics, geometry, dynamics, contact, pressure and continuous
collision. Fixed input sets remain under `tests/fixtures`. Shared transports and
process state are in `RetailTestSupport.h`; the contact kernels shared by pressure
and world simulation are declared in `RetailContactKernels.h`.

Reference comparisons exercise both numerical kernels and actual DLL entries.
They supplement complete runtime observations; they do not establish that every
physics route has been restored.
