# Toroidal bodies

`BrepPrimitives.CreateTorus(frame, majorRadius, minorRadius)` creates
the full toroidal B-rep. The frame origin is the center, Z is the axis
of revolution, and X points toward the meridian at zero degrees.
The major radius is the distance from the axis to the center of the
generating circle. The minor radius is the circle's radius. Both
radii must be finite and greater than `1e-12` model units.

```csharp
using TedToolkit.Geometry;

var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, majorRadius: 10, minorRadius: 5);
var standalone = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, majorRadius: 10, minorRadius: 5);
```

The exact rational support has degree two on both axes and a unit
square spline domain. The STEP angles run from zero to 360 degrees on
both axes. The face's rectangular UV loop contains two uses of each
seam. Opposite UV sides map to one shared spatial edge, with opposite
traversal directions. Both circular seam edges start and end at the
same model-space vertex. The interior and exterior shells use opposite
sides of the one shared face.

Equal radii produce a horn torus, where the inner latitude collapses
to an axial point. A minor radius greater than the major radius produces
a spindle torus with self-intersections. These two cases retain the
same native edge topology. The value of `Brep.IsManifoldSolid` describes
the topology and agrees with the native edge-use criterion. Geometric
singularities and self-intersections require their own checks.
The [angular overload](angular-primitives.md) constructs radial faces
of toroidal sectors and checks the profile against the axis.

## Native mapping and verification

| Native entry point | C# entry point |
| --- | --- |
| `SmApiCreateTorus` returning a body and full-turn `SmPrimitiveCreation::CreateTorus` | `BrepPrimitives.CreateTorus` |
| `SmApiCreateTorus` returning a surface and `SmTorus::CreateCanonical` | `SurfaceOfRevolution3d.CreateTorus` |

One TUnit test replays `TestSmCreateTorus`. It compares the original ring,
an obliquely placed ring, a horn, and a spindle. The native trace verifies
region and shell incidence, oriented seam uses, curve and support samples,
and standalone STEP positions and first partials. Position and derivative
vectors use an absolute comparison tolerance of `1e-10` in their respective
units. The managed checks verify that both spline seam pairs agree in
position and first partials. For the two ring fixtures, the test integrates
the actual B-spline wall and compares surface area and signed volume with
the closed forms `4π²Rr` and `2π²Rr²` and with native measurements within
`1e-4` relative error. The same regression covers six invalid radius pairs
on both entry points, including the native lower bound.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateTorusTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_TORUS_REFERENCE` to the absolute snapshot
path before running the TUnit command.
