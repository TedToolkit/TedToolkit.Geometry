# Curve sweeps

`BrepPrimitives.CreateCurveSweep` sweeps spline profile curves along a bounded
spline path. `CreateCurveSweepFromFaces` uses the selected faces' boundary edges.
`CreateCurveSweepFromEdges` uses the selected edges directly. Both selection
methods resolve typed IDs against the supplied immutable snapshot and sweep
the bounded edge geometry. Every entry point returns a `CurveSweepResult` with
the new body and separate start-cap, wall, and end-cap face IDs.

By default the first profile point is placed at the path start, and the section
rotates with the path. `CurveSweepOptions` controls bounding-box centering,
perpendicular initial alignment, translation with fixed orientation, placement
back at the profile anchor, and capping. The translation uses an exact tensor
sum of the path and profile. The rotating path uses the common sampled-frame
spline fitter. Shared section edges and rails retain the trim correspondence
through adjacent walls. Closed paths with matching sections share the terminal
seam.

For a rotating sweep, `CurveSweepScale` pairs a guide and a reference curve. The
guide domain is mapped to the path domain. At equally spaced positions the
closest distances to the reference are divided by the first distance and
interpolated as a uniform spline scale. The starting distance must be positive.
When the end scale is zero, the wall trims collapse to a single vertex. Requested
caps require closed planar profiles and generated sections of nonzero extent.

```csharp
using TedToolkit.Geometry;

var profile = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
var path = new LineSegment3d(default, new(0, 0, 10)).ToBSplineCurve();
var guide = new LineSegment3d(new(1, 0, 0), new(2, 0, 10)).ToBSplineCurve();
var result = BrepPrimitives.CreateCurveSweep([profile], path,
    new(CapEnds: true, CenterProfile: true), new(path, guide));
```

## Native mapping and verification

| Native entry point | Managed entry point | Pinned regression |
| --- | --- | --- |
| `SmApiCreateCurveSweep` and `SmPrimitiveCreation::CreateCurveSweep` | `BrepPrimitives.CreateCurveSweep` | `TestSmCurveSweep` and the curve cases of `TestSmCurveSweepFailureCleanup` |
| `SmApiCreateCurveSweepFromFaces` and `SmPrimitiveCreation::CreateCurveSweepFromFaces` | `BrepPrimitives.CreateCurveSweepFromFaces` | `TestSmCurveSweepFromFaces` and the face cases of `TestSmCurveSweepFailureCleanup` |
| `SmApiCreateCurveSweepFromEdges` and `SmPrimitiveCreation::CreateCurveSweepFromEdges` | `BrepPrimitives.CreateCurveSweepFromEdges` | The edge cases of `TestSmCurveSweepFailureCleanup` |

Each original test entry point maps to one TUnit test. The native harness keeps
the first two tests commented out in its aggregate runner. The pinned replay
invokes them directly. It verifies the original open sweeps, all placement
options on a capped rectangle, and a scaled section that collapses at the end.
The cleanup fixture compares the success and error paths for all three managed
producers. The guide, path, and source edge snapshots are compared across both
outcomes. The managed producer reports an exception for an invalid cap without
publishing a partially built body.

The differential checks cover vertices, edges, oriented incidence, wall and
cap groups, support geometry, and closed-body mass properties. Rail and fitted
surface traces are compared geometrically within `1e-5` model units. The mass
comparison permits `1e-4` relative error. The capped rectangle and linearly
scaled circle also have independent analytic volume checks.

Partitioning general self-intersecting walls or walls that collapse and reopen
inside the path remains open in Batch 08. The explicit topology selection
route of the linear sweep is described in
[non-manifold linear sweeps](non-manifold-linear-sweep.md).

```sh
for fixture in curves faces cleanup; do
done
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateCurveSweepTests/*'
```

In PowerShell, set the same three environment variables to absolute snapshot
paths before running TUnit.
