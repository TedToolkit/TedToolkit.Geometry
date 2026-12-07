# Single-edge queries

```csharp
using TedToolkit.Geometry;

var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
var edge = new BrepEdgeId(0);
var interval = disk.GetEdge(edge).Interval;
var seam = disk.ClassifyEdgeParameter(edge, interval.Min);
var nearest = disk.ClosestPointOnEdge(edge, new Point3d(3, 4, 2));
var regular = disk.TryGetEdgeTangent(edge, interval.Evaluate(.25), out var tangent);
```

`BrepEdge.Interval` contains the limits on the original support
curve. It can be a proper subinterval of the curve's natural domain.

`ClassifyEdgeParameter` checks the model-space endpoint zones first.
An input just beyond the trimmed limits can still identify a vertex.
An out-of-domain nonlinear evaluation clamps to the support's
natural endpoint. A linear support continues beyond its bounds.
Membership uses the original input parameter. The default vertex
zone is `1e-5` model units and zero tolerance allows exact overlap.

`ClosestPointOnEdge` searches the closed trimmed interval and returns
the edge ID, parameter, evaluation side, point, and distance.
Endpoint minima still reference the edge. A constant-distance range
yields its first parameter, including at the center of a circle.

`TryGetEdgeTangent` normalizes the derivative in increasing curve
parameter order. At an interior knot it uses the right derivative.
The tangent can be evaluated on the support outside the trim. It
returns false at a stationary point where the derivative cannot be
unitized.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiEdgeParameterRange` | `BrepEdge.Interval` | `Should_expose_the_original_trimmed_edge_interval` |
| `SmApiEdgeClassifyParameter` | `Brep.ClassifyEdgeParameter` | `Should_classify_an_edge_parameter_using_endpoint_proximity` |
| `SmApiEdgeClosestPoint` | `Brep.ClosestPointOnEdge` | `Should_find_the_nearest_point_within_the_edge_interval` |
| `SmApiEdgeTangent` | `Brep.TryGetEdgeTangent` | `Should_unitize_the_tangent_in_the_curve_direction` |

The native box line uses length units and the managed segment uses a
unit interval. The native disk edge is a rational spline on the
unit interval, and the managed disk edge is an analytic circle
parameterized in radians. Tests map the circular parameters through
the rational spline and compare positions or tangents at the same
spatial witnesses. Tests
use `1e-10` for model-space position and unit-vector separation and
`1e-12 + 1e-11 * abs(expected)` for scalar comparisons.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepEdgePointQueryTests/*'
```

In PowerShell, set `TEDTOOLKIT_EDGE_POINT_QUERIES_REFERENCE` to the
absolute snapshot path before running TUnit.
