# Curve and B-rep intersections

Query one face with `Brep.IntersectCurve(face, curve)` or all the faces
with `Brep.IntersectCurve(curve)`. Both overloads use the source
parameterization and accept the same bounded curve types as
[curve and surface intersections](curve-surface-intersections.md).

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var diagonal = new LineSegment3d(new(-5, -5, 5), new(15, 15, 5));
var intersections = box.IntersectCurve(diagonal);
var point = intersections.Points[0].Representative.CurvePoint;
var incidentFaces = intersections.Points[0].Witnesses;
```

## Trimmed faces

A face query restricts the supporting-surface calculation to the UV
extent of the outer trim. Signed crossings against the trim curves
classify points against the outer loop and any holes. Contacts on a trim
qualify, including isolated tangencies. A continuous support overlap is
partitioned at the trim intersections. The accepted pieces keep the
original curve interval and UV correspondence.

The curve and surface tolerance defaults to `0.001` model units.
The trim tolerance for an isolated point defaults to `1e-5` model units.
An accepted trim candidate passes a spatial gap check on the surface.
Continuous intervals are classified with a numeric UV tolerance.
Analytic and spline UV trims use their spline representations.
Other supported trim curves use a bounded spline approximation.

## Whole B-rep

The body overload groups point hits whose source positions agree within
the model tolerance. Each group keeps its face witnesses, including
distinct curve parameters that evaluate to the same position. At a
shared seam, the grouped overlap carries a trace for each contributing
face. A full trace check distinguishes two paths that share endpoints.

The pinned C API classifies a support overlap using its midpoint and groups
body overlaps by their endpoints. The managed API clips at the trim boundaries
and verifies shared paths. Pinned per-face results verify both arcs of a
circle split across two sheets.

## Native mapping and verification

| Native entry point | Managed API | Native test |
| --- | --- | --- |
| `SmApiIntersectCurveFace` | `Brep.IntersectCurve(face, curve)` | `TestSmIntersectCurveFace` |
| `SmApiIntersectCurveBrep` | `Brep.IntersectCurve(curve)` | `TestSmIntersectCurveBrep` |

Each native entry point has one TUnit comparison. The probes check
transverse points, coincident curves, a through-hole, a curved wall,
and grouping at edges and a closed curve seam. Additional trim fixtures
measure a chord and tangent on a disk and the material intervals of a
line crossing the hole.

```sh
for fixture in face brep; do
done
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/Curve*IntersectionTests/*'
```

In PowerShell, set the two environment variables to absolute snapshot
paths before running TUnit.
