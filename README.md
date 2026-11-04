# physics_RT

The Physics Building Blocks for Ballance

The original physics behavior is the reference for numerical evaluation,
collision geometry and simulation timing. IVP provides the numerical kernels;
the host preserves force storage and convex-vertex write boundaries.

Build a Win32 DLL with the Virtools SDK 2.1:

```powershell
cmake -S . -B build -A Win32 -DVIRTOOLS_SDK_PATH=<sdk-directory>
cmake --build build --config Release
```

Extended arithmetic is enabled by default. Internal diagnostics are disabled by
default and have a separate build option. See [building and checks](docs/building.md)
and the [physics state interface](docs/physics-state.md).

Complete runtime verification is performed by external observation tools.
The [verification summary](docs/verification.md) records the tested scope and limits.
