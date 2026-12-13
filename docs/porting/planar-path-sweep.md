# Planar path sweeps

`BrepPrimitives.CreateSweepAlongPlanarPath` carries bounded coplanar spline
profiles along an ordered planar path of connected spline spans. It places the
profile's bounding-box center or first point at the start of the path. The input
profiles and path remain immutable. Open paths honor `SweepEndCaps`. A closed
path reuses its initial section at the seam and has no endpoint faces.

`BrepPrimitives.CreatePlanarPathSweep` also accepts bounded analytic
curves with exact spline forms. `BrepOperations.SweepAlongPlanarPath`
takes portable profile and path curves and returns the B-rep record.

## Path plane normal

`SweepPathQueries.TryGetPlaneNormal` finds a unit normal for a directed
path within an angular tolerance. The first arc supplies its oriented
axis. Otherwise the first turn beyond the tolerance gives the normal.
A straight path receives a deterministic perpendicular. Line tangents,
circular axes and all controls of each Bézier span test the chosen normal.
Sampled tangents of a free-form span only propose the normal. The control
net decides whether the span meets the tolerance.

`SweepPathQueries.TryFitPlaneNormal` accepts caller-supplied directions,
axes and Bézier controls. The curve entry point retains the traversal of
clipped and reversed composite pieces. Call
`BrepOperations.TryGetSweepPathPlaneNormal` with `PlacedProfileCurveRecord`
entries. A partial circular span is a circle support with its angular
interval, which preserves the first arc's oriented axis.
Use `SweepPathQueries.CompareEndToStart` to check connectivity separately.

The [pinned Rust observations](../../tests/Reference/path_plane.solidcore.json)
compare the Kernel and Ops queries on 15 cases. They include an off-plane
span with planar endpoints and departures on both sides of the angular
tolerance. The managed tests replay the piece query and compare the curve
and portable-record entry points where the fixture is a geometric path.
All 299 grouped Release TUnit cases passed.

Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture path-plane --output tests/Reference/path_plane.solidcore.json`.

## Sweep construction

For straight spans, the two walls at a corner share the profile projected along
their rulings onto the tangent bisector plane. Both wall charts end on that shared
edge. Circular spans use an exact surface of revolution. Other smooth spans use a
fitted spline with common path sites and endpoint rates so neighboring walls share
their rail parameterization. Open profiles create sheets. Closed profiles with
holes and islands use even/odd containment to assign material and void regions.
`BrepRegion.IsVoid` includes bounded cavities and the exterior region.

```csharp
using TedToolkit.Geometry;

var profile = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
var first = new LineSegment3d(default, new(0, 0, 10)).ToBSplineCurve();
var second = new LineSegment3d(new(0, 0, 10), new(5, 0, 15)).ToBSplineCurve();
var tube = BrepPrimitives.CreateSweepAlongPlanarPath([profile], [first, second]);
```

## Native mapping and verification

| Native entry points | Managed entry point | Pinned regression |
| --- | --- | --- |
| `SmApiCreateSweepAlongPlanarPath` and the independent-cap `SmPrimitiveCreation::CreateSweepAlongPlanarPath` overload | `BrepPrimitives.CreateSweepAlongPlanarPath` | `TestSmSweepAlongPlanarPath` |

The single TUnit test covers every original case. It checks empty input and
invalid cap flags, the rectangle with a start cap, all four cap selections on
the straight circle, and the two-span mitered tube. It matches unique vertices,
edges, oriented loops, shells, regions, and mass properties. Curve domains,
samples, and arc lengths are captured before and after the sweep. Supplemental
cases exercise first-point placement, a quadratic spline path, a closed circular
path, and a closed circular path with nested profile loops.

The miter's analytic ellipse and the native fitted edge agree within `2e-5`
model units at native sample sites. The wall supports are compared on their common
cylinders because the native charts extend past the cuts. For the quadratic path
the test compares open rails by spatial projection and supports by distance to
the centerline within `1e-4` model units. Direct edge checks use `1e-10` elsewhere.
Mass properties are compared within `1e-4` relative tolerance when both bodies
classify the same space as material. The circular cross-section area times
the path length independently verifies the tube volumes.

The pinned closed annular-profile fixture returns the same inner and outer
surfaces and marks both bounded regions as material. The managed implementation
uses the documented nested parity, attaching the inner wall to a bounded void
and the shared material region. The fixture records both classifications and
checks the managed volume against the annular cross section times the path length.

Corners involving non-tangent curved spans and overlapping swept patches still
require the native surface intersection, trimming, and Boolean assembly path.
The current API reports an arithmetic failure for a curved corner or overlapping
miter section it cannot resolve. Those paths remain open in Batch 08.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreatePlanarPathSweepTests/*'
```

In PowerShell, set `TEDTOOLKIT_PLANAR_PATH_SWEEP_REFERENCE` to the absolute snapshot
path before running TUnit.
