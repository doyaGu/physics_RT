# Building and checks

Clone NeMo2 recursively so that the `physics_RT`, `ivp` and `libx87` revisions
are all present. IVP uses the original Ipion hull builder. The project selects
it explicitly even when reconfiguring an existing build directory.

## NeMo2 build

Run from the NeMo2 root with SDL3 3.4.20 or later available to CMake. Enable the
physics tests explicitly and build their executable:

```bash
cmake -S . -B build/physics -DNEMO_MODULES=physics_RT -DNEMO_BUILD_STATIC=ON -DCKBB_BUILD_TESTS=ON
cmake --build build/physics --config Release --target physics_rt_regression_tests
ctest --test-dir build/physics -C Release -R '^physics_rt_regression_tests$' --output-on-failure --no-tests=error
```

`NEMO_MODULES=physics_RT` selects the renderer needed by the host tests. The
static configuration provides `CK2_3DStatic`. Windows shared builds can also
build and run `physics_rt_module_tests` to check the module exports.

## Floating-point evaluation and storage

Enable `IVP_ENABLE_X87_EMULATION=ON` for the original evaluation and write-back
rules. It defaults to `ON`. The engine also enables
`VXMATH_ENABLE_X87_EMULATION=ON`; both settings are used for original replay
acceptance. The original Ipion convex hull builder remains the default.

On MSVC Win32, IVP propagates `/arch:IA32` to preserve x87 intermediate
precision and floating-point return values. VxMath owns portable extended
arithmetic through ordinary structures and functions, with the existing SIMD
abstraction for binary32 matrix work.
The non-SIMD implementation evaluates the same operations in software. Native
IVP and VxMath share the existing FPU control-word API across platforms.

## Focused host project

The focused validation project builds this module against the local CK2,
VxMath and static RenderEngine without building a GPU rasterizer. It requires
the NeMo2 component checkout and an SDL3 3.4.20+ package for the selected
architecture. Run the commands below from the NeMo2 checkout.
All builds must be out of source.

```powershell
$sdl3 = 'C:/path/to/SDL3/cmake'
cmake -S Source/BuildingBlocks/physics_RT/tests/host -B build/physics-release `
    -G "Visual Studio 17 2022" -A Win32 "-DSDL3_DIR=$sdl3" -DIVP_BUILD_TESTS=ON
cmake --build build/physics-release --config Release
ctest --test-dir build/physics-release -C Release --output-on-failure --no-tests=error
```

Use a separate directory with `-A x64` for an x64 build. Internal diagnostics
remain off. Original-runtime replay qualification is recorded separately for
each architecture.
`PHYSICS_RT_COMPONENT_ROOT` can point to another directory containing
`VxMath`, `CK2`, `RenderEngine` and `BuildingBlocks`. The host project builds
the `physics_RT` checkout nested in that `BuildingBlocks` directory.

The NeMo2 build also registers host tests when `CKBB_BUILD_TESTS`,
`BUILD_TESTING` and `CKRE_BUILD_STATIC` are enabled. The host suite exercises
the input/output ports and parameters of all 15 building blocks, behavior
execution, float rounding, matrix conversion, caching, scale, state access,
callbacks and real teardown.
IVP's 11 core tests and two extended-arithmetic tests are registered separately.
Windows shared builds additionally test loading the actual module and its
plugin/state/diagnostic exports.

## Original-image comparisons

Configure a Win32 MSVC validation directory with:

```powershell
cmake -S Source/BuildingBlocks/physics_RT/tests/host -B build/physics-diagnostics `
    -G "Visual Studio 17 2022" -A Win32 "-DSDL3_DIR=$sdl3" `
    -DIVP_BUILD_TESTS=ON -DPHYSICS_RT_ENABLE_DIAGNOSTICS=ON `
    -DPHYSICS_RT_BUILD_PARITY_TESTS=ON `
    -DPHYSICS_RT_RETAIL_DLL=C:/path/to/original/BuildingBlocks/physics_RT.dll `
    -DPHYSICS_RT_RETAIL_BIN=C:/path/to/original/Bin
cmake --build build/physics-diagnostics --config Release
ctest --test-dir build/physics-diagnostics -C Release --output-on-failure --no-tests=error
```

The scenarios in `tests/retail_scenarios.inc` cover mathematics, geometry, dynamics, contact, pressure and
continuous collision. The harness verifies the original image SHA-256 before
using its audited addresses. Candidate numerical entry points are statically
linked into the harness, so loading the original image does not resolve a
candidate DLL's imports against the original CK2/VxMath. This requires
`CKBB_BUILD_STATIC=ON`; the focused project enables it automatically.
These tests do not require committing original binaries or game assets.

Release builds omit the internal diagnostic sources and exports. Diagnostics
and the original-image harness require MSVC Win32 because their layouts,
member-function addresses and assembly follow that ABI. Enabling diagnostics
does not install runtime hooks. Ordinary arithmetic is tested independently;
the extended-arithmetic bitwise comparisons are not its acceptance criterion.

## Validate in the original installation

The normal module imports the local CK2/VxMath ABI. To run these physics
sources with the original runtime, use the separate SDK validation
project. Import libraries and headers must come from the original Virtools
2.1 SDK; the original installation supplies its existing runtime DLLs.

```powershell
cmake -S Source/BuildingBlocks/physics_RT/tests/retail-host -B build/physics-original `
    -G "Visual Studio 17 2022" -A Win32 `
    -DPHYSICS_RT_RETAIL_SDK_ROOT=C:/path/to/Virtools-SDK-2.1
cmake --build build/physics-original --config Release --target physics_RT_retail_validation
```

The resulting `Release/physics_RT.dll` is for original-runtime validation.
Use the original runtime and application data from the selected installation
for reference launches and replays. Snapshot any temporarily replaced test
modules and verify their hashes after restoration.
Do not deploy the ordinary module into that original runtime: its C++
imports differ even though the public plugin entry points have the same names.
