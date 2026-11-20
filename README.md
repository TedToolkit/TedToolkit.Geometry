# TedToolkit.Geometry

TedToolkit.Geometry is a pure C#, double-precision geometry kernel for .NET, with a scope
similar to [SolidCore](https://github.com/tangency-labs/solidcore). The project ports SMLib's
geometry and solid modeling capabilities and gives them C# APIs. The library targets .NET 10
and has no external runtime dependencies.

Kernel scope includes geometry evaluation, B-rep topology, solid modeling operations, geometry
queries, and tessellation that returns mesh data. Viewers, rendering, interactive CAD tools,
and OpenUSD, Hydra, OCCT and Python integration belong to host applications and adapters.

The current preview evaluates clamped, non-periodic 3D B-spline and NURBS curves and surfaces. See
[the porting inventory and batch plan](docs/porting/README.md) and
[the geometry model](docs/geometry-model.md).

## Evaluate a curve

```csharp
using TedToolkit.Geometry;

var curve = new BSplineCurve(
    degree: 2,
    controlPoints: [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
    knots: [0, 0, 0, 1, 1, 1],
    weights: [1, Math.Sqrt(0.5), 1]);

Point3d point = curve.Evaluate(0.5);
var (_, derivative) = curve.EvaluateWithDerivative(0.5);
```

Omit weights for a polynomial curve. Provide the expanded knot vector and Cartesian control
points. The constructor copies its input. The evaluation domain includes both endpoints.
The derivative is with respect to the input parameter. At an interior knot the API uses the
right span, and at the final endpoint it uses the left span. A stationary point has a zero derivative.

A `BSplineSurface` takes expanded knots for both directions and a flat control grid with
V varying fastest. Use `Evaluate(u, v)` for the position and `EvaluateWithDerivatives(u, v)`
for the position and the two first partial derivatives.

## Build and test

From this directory with a .NET SDK that supports .NET 10:

```sh
dotnet build TedToolkit.Geometry.slnx -c Release
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
```

TUnit runs analytic geometry checks, adapted SMLib regressions, and comparisons against the
checked-in C++ reference results. The reference input includes the rational cubic from
`TestSmCreateCanonicalCurve`. The suite also adapts the insufficient control point, NaN
parameter, and past-end parameter cases from `TestSmCurves.cpp`. Surface tests use the
bicubic net and invalid control-grid sizes from `TestSmSurfaces.cpp`.

## Regenerate the C++ reference

Use CPython 3.12 on a platform supported by the NVIDIA wheel. On Windows, the wheel uses
the Microsoft Visual C++ Redistributable. In a dedicated Python environment, run:

```sh
python -m pip install --require-hashes --no-deps -r tests/Reference/requirements.txt
python tests/Reference/generate_smlib_reference.py --output .reference/curves.smlib.json --surface-output .reference/surfaces.smlib.json
```

The script calls the official `usd-brep==1.0.2` bindings for curve and surface construction
and evaluation. It verifies native rejection cases and emits the upstream revision, input
fingerprint, and sampled values. The wheel hashes are pinned for Windows
x86-64 and Linux x86-64 and ARM64.

Compare C# with the newly generated results in PowerShell:

```powershell
$env:TEDTOOLKIT_GEOMETRY_SMLIB_REFERENCE = (Resolve-Path .reference/curves.smlib.json).Path
$env:TEDTOOLKIT_GEOMETRY_SMLIB_SURFACE_REFERENCE = (Resolve-Path .reference/surfaces.smlib.json).Path
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
Remove-Item Env:TEDTOOLKIT_GEOMETRY_SMLIB_REFERENCE, Env:TEDTOOLKIT_GEOMETRY_SMLIB_SURFACE_REFERENCE
```

On POSIX shells, set the same two variables to their absolute snapshot paths.

The comparison allows a component error of `1e-12 + 1e-11 * abs(expected)`. One stationary
endpoint has an explicit behavior test. The native API asks `SmCurve::Evaluate` for a
tolerance-sized tangent at that point, and the managed API returns the analytic zero
derivative. The reference data preserves the native result.

## SMLib port

The parity baseline is [USD BRep v1.0.2](https://github.com/NVIDIA-Omniverse/usd-brep/tree/9701dd0cf4b8f4fe379290b3032e9407deb220df),
including the SMLib geometry operations exposed through `SM_API`. [The baseline file](smlib-pin.json)
pins the release tag, commit, reference wheel version, and source archive. Geometry uses its own
NuGet version to describe the managed API and its release maturity. The baseline and capability
evidence are documented in [the porting plan](docs/porting/README.md#versioning).

## License

[Apache-2.0](LICENSE). See [NOTICE](NOTICE) for source and test attribution.
