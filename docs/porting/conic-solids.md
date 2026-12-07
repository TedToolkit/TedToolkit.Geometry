# Capped cones and cylinders

`BrepPrimitives.CreateCone(frame, baseRadius, topRadius, height)` creates
a circular solid whose base lies at the frame origin and whose top lies
along positive Z. The radii are nonnegative, and at least one must
exceed `1e-12` model units. Equal radii produce a cylinder. The
`BrepPrimitives.CreateCylinder(frame, radius, height)` overload takes
one positive radius. Both factories require a finite height greater
than `1e-12` model units.

Each solid uses one exact rational B-spline wall with a shared seam.
Each positive-radius end has a planar disk with a circular edge shared
by the cap and wall. A zero-radius end has a single apex vertex and a
UV trim across that end of the wall's parameter rectangle. The trim
collapses to the apex in model space. It is included in
`BrepLoop.TrimCount` and can be read with `Brep.GetLoopTrim`. The
spatial traversal through `GetLoopEdgeUse` contains the two seam uses
and any circular edge uses.

```csharp
using TedToolkit.Geometry;

var cone = BrepPrimitives.CreateCone(Frame3d.Identity,
    baseRadius: 3, topRadius: 0, height: 5);
var cylinderSurface = SurfaceOfRevolution3d.CreateBoundedCylinder(
    Frame3d.Identity, radius: 3, height: 5);
```

For standalone surfaces, use `SurfaceOfRevolution3d.CreateCone` or
`CreateBoundedCylinder`. The STEP domain uses circumferential degrees
and axial height. Cones with distinct radii use the rational spline U
interval `[0, 1]`. A cylinder, including the equal-radius cone factory
case, uses `[0, 2πr]` for spline U. The general analytic cone surface
accepts finite positive heights and positive radii below the native
SM_API dimension threshold.

## Certified primitive volume

`Brep.TryGetVolumeEnclosure` certifies the oriented volume of full cylinders,
spheres and ring tori with their constructor charts. Use
`Brep.TryCertifyOutwardPrimitive` with a `BrepPrimitiveTemplate` to supply
the placement and dimensions explicitly. Boxes also support this template
comparison.

The certificate checks the material-side orientation, surface control nets
and UV trims. It bounds their signed-flux difference from the ideal solid
and accounts for the strips and caps closing gaps in the modeled boundary.
The template comparison returns a volume interval when its lower bound is
positive.

## Native mapping and verification

| Native entry point | C# entry point |
| --- | --- |
| `SmApiCreateCone` returning a solid and the full-turn `SmPrimitiveCreation::CreateCone` route through `sm_CreateConicSolid` | `BrepPrimitives.CreateCone` |
| `SmApiCreateCylinder` returning a solid and `SmPrimitiveCreation::CreateCylinder` through `sm_CreateConicSolid` | `BrepPrimitives.CreateCylinder` |
| `SmApiCreateCone` and `SmApiCreateCylinder` returning a surface | `SurfaceOfRevolution3d.CreateCone` and `CreateBoundedCylinder` |

The pinned probe runs `TestSmCreateCone` in full. One TUnit test maps to
that entry point, including zero radii, negative radii, and negative
heights. It compares the original frustum, a translated apex at each
end, both cylinder entry points, and an obliquely placed narrowing
frustum. The comparison matches oriented topology and model-space
samples within `1e-10` model units. It checks the singular trim on
both sides of the wall, clockwise versus counterclockwise cap
orientation, and agreement between each oriented UV trim and its
associated spatial boundary. It integrates the cap boundaries and
compares conic surface area and enclosed volume with the native
measurement within `1e-4` relative error.

Managed caps use frame-aligned model-unit UV charts. Native fitted
cap charts use their own axes and extents, so cap comparison evaluates
planes and oriented rims in model space. A native top radius of
`1e-7` lies below the captured B-rep tolerance of `1e-5`. The native
result has two faces and omits the top cap. The managed result has
three faces and retains the small exact rim and cap. The same TUnit
test verifies both recorded behavior and managed closure at that
size. The [angular factory overloads](angular-primitives.md) construct
conic sectors and cones with independently tilted ends.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateConeTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_CONIC_SOLIDS_REFERENCE` to the absolute
snapshot path before running the TUnit command.
