# B-rep transformations

```csharp
using TedToolkit.Geometry;

var local = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
var rotated = local.Rotate(default, new Vector3d(0, 0, 1), Math.PI / 4);
var world = rotated.Translate(new Vector3d(10, 0, 2));
var reflected = world.Scale(new Vector3d(-1, 2, 0.5));
```

Each operation returns an immutable snapshot. It maps vertex locations,
spatial edge curves, and face supports. Topology IDs, edge intervals,
surface UV domains, trim curves, and attribute values are retained.
An orientation-reversing map reverses the oriented face uses so that
the mapped face normals still point into their assigned regions.

`Transform` accepts a finite affine `Transform3d` with an invertible linear
part, including shear and reflection. `Rotate` takes radians and follows the
right-hand rule. `Scale` takes signed factors along the world axes and an
optional fixed point. Scale factors must have absolute value above `1e-12`.
Singular affine maps and invalid rotation axes raise argument exceptions.

Spline supports retain their knots and weights. Circles and circular arcs
retain their analytic type when the mapping leaves the circle's plane
uniformly scaled. Other affine images can retain the source curve and
evaluate the mapped points and derivatives on its original parameter domain.
This preserves exact correspondence between spatial edge parameters and UV
trims under a change of representation, such as a circle becoming an ellipse.
Native nonuniform scaling can convert analytic supports to NURBS.

## Native mapping and verification

| Native entry point | Managed API | Upstream TUnit counterpart |
| --- | --- | --- |
| `SmApiTransform` | `Brep.Transform` | `Should_match_test_sm_transform` |
| `SmApiRotate` | `Brep.Rotate` | `Should_match_test_sm_rotate` |
| `SmApiTranslate` | `Brep.Translate` | `Should_match_test_sm_translate` |
| `SmApiScale` and `SmApiScaleByPt` | `Brep.Scale` | `Should_match_test_sm_scale` |

Topology counts and failure statuses are compared exactly. Spatial samples
use an absolute tolerance of `1e-10` model units. Areas and volumes use
`1e-6` relative tolerance against analytic values and four times that
against the pinned integrator. Centroids use an absolute tolerance scaled
by the cube root of the volume against analytic values, and `1e-7` model
units against the native capture.

The tests verify the B-rep cases. The native owned-object rejection and
standalone geometry and PolyBrep cases remain recorded in their upstream
test status. Managed geometry objects are immutable, so each transformation
produces a value without mutating geometry through another owner's reference.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/SmTransformTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_TRANSFORMS_REFERENCE` to the absolute
snapshot path before running TUnit.
