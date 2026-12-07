# Planar B-rep primitives

`BrepPrimitives.CreatePlanarRectangle` constructs a sheet from the frame origin
with positive extents along its X and Y axes. `CreatePlanarCircle` constructs
a disk centered at the frame origin with a positive radius. Both use an
orthonormal, right-handed frame and model-space dimensions. The rectangle has
four vertices and four line edges. The disk has one exact circle edge whose
endpoints reference the same seam vertex.

A `Brep` is a read-only topology snapshot. Its typed IDs are local to the
snapshot. The exterior region owns one shell, which uses both sides of the
same face. Each side traverses the same loop. The reversed side reverses
the loop order and the direction of each edge use.

Each face has an exact bilinear B-spline support on `[0, 1] × [0, 1]`. Its
boundary is defined by an ordered loop of exact UV lines or a UV circle.
The disk follows the upstream support construction. The support frame is
derived from the normal and its square half-size is 1.1 times the half-diagonal
of the circle's axis-aligned rational control-hull bounds. This also applies
when the input frame is oblique to the world axes.

```csharp
using TedToolkit.Geometry;

var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2);
var side = body.Shells[0].Faces[0];
var face = body.GetFace(side.Face);
var use = body.GetLoopEdgeUse(side, face.Loops[0], 0);

var point = body.EvaluateEdgeUse(use, 0.5);
var uv = body.EvaluateParameterCurve(use, 0.5);
var pointOnFace = face.Surface.Evaluate(uv.X, uv.Y);
```

The fraction follows the oriented edge use in both spaces. The native fixtures
have a rectangular-trim flag set on both supports and leave their UV curves
empty. The managed face boundary comes from its loop, with an explicit UV
curve on every edge use.

## Native mapping and verification

| Pinned native entry point | C# entry point | TUnit regression |
| --- | --- | --- |
| `SmApiCreatePlane` returning a sheet, via `SmPrimitiveCreation::CreateRectangle` | `BrepPrimitives.CreatePlanarRectangle` | `CreatePlanarRectangleTests` replays `TestSmCreatePlane`. |
| `SmApiCreatePlane` returning a surface | `BSplineSurface.CreatePlanePatch` with physical U and V intervals | The same `TestSmCreatePlane` regression covers both overloads. |
| `SmApiCreatePlanarCircle`, via `SmPrimitiveCreation::CreateCircle` and `SmSurface::CreatePlaneWith3DCurves` | `BrepPrimitives.CreatePlanarCircle` | `CreatePlanarCircleTests` replays `TestSmCreatePlanarCircle`. |

The native programs execute the original test functions and record the
fixtures, including translated, axially rotated, and oblique placements.
The comparisons check the original success and zero-size failure cases,
topology counts and sharing, loop order and directions, model-space edges,
and support domains and samples. The managed checks also verify loop closure,
opposite UV winding on the back side, and agreement between every sampled
spatial edge and its UV trim mapped onto the supporting surface. Point
comparisons use an absolute tolerance of `1e-10` in model units.

```bash
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreatePlanar*Tests/*'
```

In PowerShell, set the same two environment variables with `$env:` before
running the TUnit command.
