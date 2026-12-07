# Curve and surface intersections

`BSplineSurface.IntersectCurve` searches a curve interval and a surface
UV rectangle. Use a spline, a line segment, a line with explicit finite
parameters, or a composed UV curve on the same surface whose parameter
trace fits its source rectangle.

```csharp
using TedToolkit.Geometry;

var surface = BSplineSurface.CreatePlanePatch(Frame3d.Identity, new Bounds2d(0, 0, 2, 2));
var curve = new LineSegment3d(new(1, 1, -2), new(1, 1, 2));
var intersections = surface.IntersectCurve(curve, tolerance: 1e-5);
```

An isolated contact carries the original curve parameter, surface UV,
one-sided knot limits, and both spatial positions. A nearby tangency
can qualify within the model-space tolerance. Distinct parameters
can return the same spatial position, including the two ends of a
closed curve. The default tolerance is `0.001` model units, as in the
pinned C API. A contact-free result has empty spans.

Each overlap gives the source interval and a `CurveOnSurface` trace
that evaluates the UV correspondence in the input parameterization.
For affine charts, Bernstein plane roots identify isolated contacts and
split overlaps at the UV boundaries. Non-affine charts use curve and
surface subdivision, local root and minimum refinement, and sampled
verification of fitted coincidence traces. The numeric search uses a
finite subdivision budget. Distinct solutions closer than its parameter
resolution and arbitrary fitted coincidences on folded supports need
further conformance cases. The [B-rep overloads](curve-brep-intersections.md)
apply the surface result to trimmed faces and aggregate spatial contacts.

## Native mapping and verification

| Native entry points | Managed API | Native test |
| --- | --- | --- |
| `SmApiIntersectCurveSurface`, `SmSurface::GlobalCurveIntersect` | `BSplineSurface.IntersectCurve` | `TestSmIntersectCurveSurface` |

One TUnit test compares the pinned C API results and the kernel's
parameter correspondences. The original regression covers a circle
crossing a tilted plane and a circle coincident with a planar surface.
The supplemental probes compare planar and curved range clipping,
tolerance contacts, an empty search, and crossings of a rational cylinder.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/CurveIntersectionTests/*'
```

In PowerShell, set the same environment variable to the absolute snapshot
path before running TUnit.
