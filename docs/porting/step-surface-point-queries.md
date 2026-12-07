# Point queries in STEP coordinates

`SurfaceOfRevolution3d.SolveStepPoint` searches a closed STEP rectangle
for nearest points, farthest points, normal connectors, or contacts within
a model-space tolerance. It returns `SurfacePointSolution` values in
STEP parameter order. A result can be an isolated UV pair or a rectangular
family of solutions. The point and distance represent the lower UV pair.

```csharp
using TedToolkit.Geometry;

var surface = SurfaceOfRevolution3d.CreateCylinder(Frame3d.Identity, 2, new(-2, 3));
var sector = new Bounds2d(30, -1, 150, 2);
var closest = surface.SolveStepPoint(new(3, 0, 0.4),
    new(SurfacePointQuery.Closest, DistanceTolerance: 1e-6), sector);
```

The search includes boundaries and can retain both UV representatives of a
seam. A connector in a normal query is perpendicular to the available
surface tangents. `SingleResult` keeps one best component. Its result can
still be a continuous family.

On the axis of revolution, the distance and the meridian stationarity
condition are independent of the sweep angle. The solver searches one
meridian and returns its results across the allowed sweep. A target whose
transverse distance falls within the roundoff of the world placement uses
the same path. On an off-axis spherical sector, the azimuth selects the
eligible meridians, and circular-arc point queries solve the latitude.
The pole is checked against the inward meridians of the rectangle. Other
off-axis queries use the same bounded solver as `BSplineSurface.SolvePoint`
and map the result rectangles back to STEP. The rational representation is
cached for repeated queries on the immutable surface.

Plane patches and parameterized extrusions already use physical STEP units
in their spline representation. Call `BSplineSurface.SolvePoint` directly
on those splines.

The existing `my_test_analytic_surfaces` TUnit method runs all 12 original
11-by-11 inversion grids. It checks the native STEP witnesses, verifies the
managed contact distances, and samples the returned solution families.
The same method also checks the 12 original diagonal lifts. The native
probe runs the upstream regression with its graphics and diagnostic dumps
disabled.

The original native inside-out cone grid uses positive spline V and
evaluates every site at the apex. A second 121-site grid evaluates the
intended STEP points and inverts them directly in C++. The managed replay
checks those targets and their solutions using the signed spline domain.

Seventeen focused C++ queries cover all four query modes, search rectangles,
axial families, distance limits, and single results. Continuous angular
regions replace the native lists of samples at the axis and at poles.
The managed far-side cylinder normal is verified by its tangent products.
The opposite connector has length `5` and is excluded by the `2.5` limit.
For the near-pole sphere contact the native search returns no point, while
the managed result recovers the sampled azimuth and latitude within the
requested `1e-9` model-space tolerance. For the constrained farthest sphere
case, the native query returns the south pole at distance `2.69258`. The
managed meridian extremum is at azimuth `90` and latitude approximately
`-26.5651`, at distance `2.91309`.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/AnalyticSurfaceRegressionTests/*'
```
