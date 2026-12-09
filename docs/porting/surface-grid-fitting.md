# Surface grid fitting

`BSplineSurface.InterpolateGrid` creates a clamped polynomial surface that
passes through a rectangular sample grid. The input runs in U-major order
with V varying fastest. Both directions can take explicit increasing sample
parameters. The overload that generates parameters supports uniform,
chord-length, and centripetal spacing on the unit square. The explicit overload
can also use supplied clamped knot vectors.
[SolidCore grid fitting](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore/src/nurbs/srf_fit.rs)

```csharp
var exact = BSplineSurface.InterpolateGrid(samples, uSites, vSites, degreeU: 3, degreeV: 3);
var fit = BSplineSurface.ApproximateGrid(samples, countU: 12, countV: 10,
    controlCountU: 6, controlCountV: 5, degreeU: 3, degreeV: 3);
```

Distance-based spacing computes normalized cumulative distances for each
sample line and averages the sites across the contributing lines.
Centripetal spacing uses the square root of each chord length. A line whose
total spacing is at most `1e-7` contributes no sites. Each axis needs a
contributing line and distinct resulting sites.

`HomogeneousBSplineSurface` exposes the same spacing and interpolation for
four-dimensional samples. Distances include the unprojected numerator and
weight, and the fitted controls preserve signed and zero weights. Use
`GetGridInterpolationParameters` to query the sites for both axes or just one.
A directional query for a collapsed axis returns zeros followed by one, with
a singleton represented by one.

`ApproximateGrid` uses the requested degrees and control counts. It clusters
the sample parameters to place interior knots, then solves an endpoint-fixed
least-squares problem along U and along V. With two controls along an axis,
the fit uses the first and last line for that direction. The four sample
corners remain exact for either fitting method. The interpolation and
least-squares systems each reuse one factorization per axis.

`ApproximateOrderedPoints` uses chord-length spacing and one control per
sample in each direction. The two degrees default to three and can be set
independently. `CreateCubicFromControlPoints` takes a control net directly and
uses uniformly spaced clamped knots. Both require an exact grid size and have
matching `SurfaceOperations` methods returning portable spline records.
[SolidCore surface constructors](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore/src/primitive/api_surface_ops.rs)

## Verification

The pinned [Rust capture](../../tests/Reference/SolidCore/src/surface_grid_fits.rs)
and [TUnit tests](../../tests/TedToolkit.Geometry.Tests/SurfaceGridFittingParityTests.cs)
compare sites, knot vectors, Cartesian and homogeneous control nets, scalar
function values, portable reconstruction, and input refusals. Independent
checks evaluate the interpolants at their sample sites and exercise scaling
for large input values.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture section-blend --output .reference/section_blend.solidcore.json
TEDTOOLKIT_SECTION_BLEND_REFERENCE="$PWD/.reference/section_blend.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- \
    --treenode-filter '/*/*/SurfaceGridFittingParityTests/*'
```
