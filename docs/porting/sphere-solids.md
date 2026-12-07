# Spherical solids

`BrepPrimitives.CreateSphere(frame, radius)` creates a one-face
sphere centered at the frame origin. The local Z axis passes through
the poles. A meridian edge is shared by two opposing sides of the
UV rectangle. Two UV trims collapse to the pole vertices, completing
the parameter-space loop.

`BrepPrimitives.CreateSphereWithoutPoles(frame, radius)` creates the
same spherical boundary with four nonsingular rational patches.
The two bands sweep 180 degrees each around the local Y axis between
planes at `Y = ±0.8 × abs(radius)`. The two caps use rotated charts.
Four latitude semicircles and two band junctions form the six shared
edges. The caps use inverse images of the shared circular edges in
their spherical charts. The first and second derivatives of those
UV trims come from the chart Jacobian and the chain rule. Native
`CreateSphereNoPole` fits projected cap trims to a tolerance.

The overload `BrepPrimitives.CreateSphereWithoutPoles(frame, radius,
tolerance)` fits the cap traces as UV splines in the shared edge
parameters. The supplied tolerance is stored on the body. The fit
is checked by evaluating corresponding points on each cap and
spatial circular edge. Use `BrepOperations.CreateSphereWithoutPoles`
to build a portable Record for this fitted representation.

```csharp
using TedToolkit.Geometry;

var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
var fourPatches = BrepPrimitives.CreateSphereWithoutPoles(Frame3d.Identity, 10);
```

For both factories, the magnitude of the signed radius must be finite
and greater than `1e-12` model units. A negative radius reverses the
support orientation and the exterior shell uses the reversed side of
each face. The closed boundary encloses the same sphere for either
sign. The B-rep APIs retain the native finite radius threshold.

## Native mapping and verification

| Native implementation | Managed entry point |
| --- | --- |
| `SmApiCreateSphere`, full-turn `SmPrimitiveCreation::CreateSphere`, and `SmSphere::CreateCanonical` | `BrepPrimitives.CreateSphere` |
| `SmApiCreateSphereNoPole` and `SmPrimitiveCreation::CreateSphereNoPole` | `BrepPrimitives.CreateSphereWithoutPoles` |

The [portable construction tests](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/PrimitiveSolidConstructionTests.cs)
use [fixed SolidCore results](../../tests/Reference/primitive_solids.solidcore.json)
for the default and explicit tolerance routes. They check the
four-patch topology, matched trim limits and spatial lifts, Record
round trips, area, volume, and welded meshes.

The pinned probe executes `TestSmCreateSphere` in full, capturing the
original positive-radius sphere and negative-radius pole-free sphere.
It adds a negative one-face sphere, a translated four-face sphere, and
an oblique fixture of each topology. The single mapped TUnit test
compares oriented incidence, surface and edge samples within `1e-10`
model units, outward face normals, and UV closure. It verifies cap
trim derivatives through the composed spatial edge, including knots
and one-sided endpoints. Native area and volume are compared with
the exact spherical formulas within `1e-4` relative error.

The same TUnit method validates all ten distinct failed-output cases
from the native aggregate. It exercises the full-sphere, pole-free
sphere, cone, cylinder, torus, cylindrical box, partial-sphere,
partial-cone, partial-torus, and elliptic-end-cone factory routes.
The [angular primitive guide](angular-primitives.md) describes the
sector and tilted-end fixtures recorded alongside the spheres.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateSphereTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_SPHERE_SOLIDS_REFERENCE` to the absolute
snapshot path before running the TUnit command.
