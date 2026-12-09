# IGES spline geometry

`IgesSplineConverter` converts parsed 126 curve and 128 surface data to the
managed geometry types. Supply expanded knots, Euclidean controls, and the
ordered parameter bounds from the entity. Surface controls use U-major order
with V varying fastest. Weights are optional. All supplied weights must lie
in `[0.001, 100]`, and a common weight yields a polynomial spline.

```csharp
var curve = IgesSplineConverter.ImportCurve(degree, points, knots,
    (startParameter, endParameter), weights);

var surface = IgesSplineConverter.ImportSurface(degreeU, degreeV, countU, countV,
    surfacePoints, knotsU, knotsV, (startU, endU), (startV, endV), surfaceWeights);
```

Use `ImportCurve2d` for planar entity data. It takes `Point2d` controls and
returns a polynomial or homogeneous planar spline. The regular
`CurveConverter`, `UvCurveConverter`, and `SurfaceConverter` support portable
record conversion after import.

Clamping inserts the authored bounds and discards the exterior controls.
When a single junk knot surrounds an otherwise repeated end, the converter
replaces that knot with the bound. It repairs excess internal multiplicities
by merging the affected controls in homogeneous coordinates, and removes
extra end copies while keeping the outermost controls. Raw nonfinite numbers
and array lengths that differ from the declared geometry are refused.

## Canonical knot runs

`CanonicalSplineConverter` accepts knot values paired with multiplicities
through `SplineKnotRuns`. The curve constructors materialize only the knot
prefix required by the degree and control count. When there is no explicit
trim, the bounds come from the full sequence described by the runs.
The surface constructor derives both dimensions from the expanded counts
and checks them against the supplied control grid before expanding either axis.
It treats the weights as unit weights when every weight differs from one by
at most `1e-12`. After expansion, all three canonical constructors use the
same clamping and knot-repair routines as the IGES constructors.

The [pinned Rust source](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore/src/nurbs/iges.rs)
and [TUnit replay](../../tests/TedToolkit.Geometry.Tests/IgesSplineConverterTests.cs)
cover the imported control nets, knots, evaluations, and rejected inputs.
Tests also compare selected trimmed results with independent evaluation of
the original unclamped spline and check portable conversion.
[Canonical spline tests](../../tests/TedToolkit.Geometry.Tests/CanonicalSplineTests.cs)
verify the bounded expansion and the curve and surface forms from canonical data.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture section-blend --output .reference/section_blend.solidcore.json
TEDTOOLKIT_SECTION_BLEND_REFERENCE="$PWD/.reference/section_blend.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- \
    --treenode-filter '/*/*/(IgesSplineConverterTests|CanonicalSplineTests)/*'
```
