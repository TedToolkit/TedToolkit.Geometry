# Edge bounds and length

```csharp
using TedToolkit.Geometry;

var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
var edge = new BrepEdgeId(0);
var loose = sheet.GetEdgeBounds(edge);
var tight = sheet.GetEdgeBounds(edge, BrepBoundsMode.Tight);
var length = sheet.GetEdgeLength(edge, accuracy: 1e-6);
```

`GetEdgeBounds` returns a world-axis-aligned `Bounds3d`. Loose
spline bounds enclose the control points of spans overlapping the
trim. A single quadratic or cubic Bézier uses a midpoint subdivision
to tighten that control enclosure. Uniform linear curves use their
trimmed endpoints.

Tight bounds combine the topological vertices with coordinate extrema.
As in SMLib, the curve search is skipped when the vertex box encloses
the support enclosure to roundoff. The spline search also includes the
final support knot and low-continuity knots from the natural domain.
These extra witnesses can extend the result beyond the trim and, on a
multi-span spline, beyond the loose control enclosure. For support
curves that require fitting, both modes use a bounded spline
approximation with a padding based on the fitting tolerance.

`GetEdgeLength` measures only the traced arc within the trim. Accuracy
is a positive absolute distance in model units. Lines and circular
arcs have closed-form lengths. Spline spans share the error budget,
and the managed implementation integrates their speed with adaptive
Gauss–Legendre quadrature. SMLib uses Romberg integration for its
nonlinear Bézier subspans. The circle above has length `4 * Math.PI`.

`SampleEdgeBySag` returns points with their original edge parameters in
trim order. It keeps both endpoints and subdivides nonlinear curves by
midpoint deviation and end-tangent turn. `EstimateDistanceToEdge`
starts at the closest sample and refines inside the same trimmed interval.
The subdivision and local search have finite work limits. TUnit compares
the complete sequence and estimated distance with the
[pinned Rust queries](../../tests/Reference/edge_sag_queries.solidcore.json)
for clipped lines and arcs, a full circle, and a clipped rational spline.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiEdgeBoundingBox` | `Brep.GetEdgeBounds` | `Should_bound_an_edge_with_the_selected_enclosure` |
| `SmApiEdgeComputeLength` | `Brep.GetEdgeLength` | `Should_measure_arc_length_only_between_the_edge_limits` |

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepEdgeMetricsTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_EDGE_METRICS_REFERENCE` to the
absolute snapshot path before running TUnit.
