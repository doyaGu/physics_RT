# physics_RT

Physics building blocks for the Virtools runtime. IVP supplies the numerical
and collision kernels. The module connects them to behavior execution, object
geometry and simulation timing.

Build the module from a recursive NeMo2 checkout. See
[building and checks](docs/building.md) for the integrated build, focused host
project and original-runtime validation. The [physics state interface](docs/physics-state.md)
describes the versioned API, and [verification](docs/verification.md) records the
scope of current checks and links to the historical reference results.

The module and its fixtures are covered by [LICENSE](LICENSE). IVP and its
numerical dependency retain their own licenses.
