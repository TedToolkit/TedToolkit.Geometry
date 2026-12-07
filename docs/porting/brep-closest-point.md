# B-rep closest points

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var query = new Point3d(-3, -4, 5);
var nearest = box.ClosestPointTo(query);
var tied = box.ClosestPointsTo(query);
```

`ClosestPointTo` returns one boundary witness or null for an empty
snapshot. A vertex within tolerance qualifies first, followed by an
edge within tolerance. Once those tests are exhausted, the query
chooses the smallest distance. Snapshot order breaks exact ties.

`ClosestPointsTo` searches all three topology dimensions and keeps
witnesses within tolerance of the smallest distance, ordered by
distance. A witness contains the original vertex, edge, or face ID,
the applicable curve parameter and evaluation side or surface UV,
and the position and distance in model space. For the query above the
edge and its two incident faces all report the same position. At a box
corner the vertex, three edges, and three faces each contribute a witness.

The default zone tolerance is `1e-5` model units. The face solver finds
bounded minima on the supporting spline and applies UV trim membership.
A support point just outside the UV trim can qualify when its spatial
distance to the trim is within tolerance. The exact closest trim edge
can also contribute a witness at a different position. For a
constant-distance component the array reports interval endpoints or
rectangle corners. Separate parameters of a closed seam can describe
the same spatial point.

Analytic and spline edges use their point solvers. Other edge types use
a parameter-preserving spline as a source of seeds, then refine on the
original curve. That route is bounded by the fit and refinement
precision. Native comparisons currently cover analytic and spline
edges, including a wire, circle, and meridian.

`FindFace` returns the face from the nearest face witness in the distance
band of the overall boundary minimum. A wire or isolated vertex can set
that minimum. Face membership uses the kernel trim tolerance independently
of the caller's distance band. The default band is `1e-3` model units.
Fixed-version [SolidCore observations](../../tests/Reference/face_selection.solidcore.json)
cover box faces, edge and corner ties, isolated vertices, and an inner trim.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiBrepClosestPoint` | `Brep.ClosestPointTo` | `Should_select_one_closest_brep_witness` |
| `SmApiBrepClosestPointAll` | `Brep.ClosestPointsTo` | `Should_keep_all_tied_brep_witnesses` |

The probe calls both C APIs for 22 inputs and captures the parameter
counts from `SmTopologySolver::BrepPointSolve` to distinguish vertices,
edges, and faces. The managed comparisons cover the 21 inputs that
have a B-rep instance. The capture also records the C API's invalid
status for a null pointer.

The comparisons match witness counts, dimensions, positions and
distances. They evaluate the returned parameters on the original
managed entities and recompute the Euclidean distances. Equivalent
single-result ties compare the selected position against the native
set of equally close points. The through-hole charts differ between
the native Boolean fixture and the managed sweep fixture, so their
parameter witnesses are validated in model space.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepClosestPointTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_CLOSEST_REFERENCE` to the absolute
snapshot path before running TUnit.
