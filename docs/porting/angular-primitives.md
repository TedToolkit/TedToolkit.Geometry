# Angular primitives and tilted ends

The `BrepPrimitives.CreateSphere`, `CreateCone`, `CreateCylinder`, and
`CreateTorus` overloads with start and end angles revolve a closed
meridian profile about the frame's Z axis. Angles are in degrees from X
toward Y. Use increasing angles, with a span no larger than one turn
within the native angular comparison tolerance. For a seam-crossing
interval, pass an unwrapped end angle such as 430 after a start angle
of 300.

```csharp
using TedToolkit.Geometry;

var sector = BrepPrimitives.CreateTorus(Frame3d.Identity, 4, 1.5, 300, 430);
var frustum = BrepPrimitives.CreateCone(Frame3d.Identity, 2.5, 1.2, 5, 15, 145);
var tilted = BrepPrimitives.CreateConeWithEllipticEnds(
    Frame3d.Identity, 3, 2, 6, new Vector2d(12, 10), new Vector2d(16, -7));
```

Two radial faces share the end profiles with the swept walls. A
profile edge along the rotation axis is shared by the radial faces.
A profile vertex on the axis creates a singular UV trim where that
vertex bounds a swept wall. A radial line at constant height produces
a planar sector. A toroidal disk can touch the axis on a horn
torus. Sweeps below `359.99999°` reject a disk that crosses the axis.
Signed sphere radii are supported by the exact-turn branch, which uses
the canonical primitive with the caller's frame. The near-turn fallback from
`359.99999°` uses the full-sweep support and its seam orientation.

`CreateConeWithEllipticEnds` projects the two rows of circular cone
controls along their rulings onto the corresponding end planes. The
spline retains the original rational weights. The two components of
each tilt vector give the local X and Y height slopes after taking
their tangents. With end caps, both radii must be positive. The open
variant supports one apex and puts both sides of the single face on
one exterior shell. Managed planar faces use local UV charts, with
the native comparison performed in model space.

The same factories are available through `BrepOperations` and return
portable B-rep records. `CreateCylindricalBox` constructs a hollow
cylindrical sector between two radii. Its wall trims use the same
arc-length-scaled parameters as their shared circular edges. The
managed whole-turn branch constructs a tube with two annular caps and
admits angles within `0.0001°` of a whole turn. The pinned SolidCore
factory caps the admitted sweep at `360°` and its three-point circle fit
can fail at exactly `360°`.

## Native mapping and verification

| Native entry point | Managed entry point |
| --- | --- |
| `SmApiCreatePartialSphere` | `BrepPrimitives.CreateSphere` with angles |
| `SmApiCreatePartialCone`, `SmApiCreatePartialCylinder` | `BrepPrimitives.CreateCone` and `CreateCylinder` with angles |
| `SmApiCreatePartialTorus` | `BrepPrimitives.CreateTorus` with angles |
| `SmApiCreateConeEllipticEnds`, `N_ConeEllipticEnds` | `BrepPrimitives.CreateConeWithEllipticEnds` |
| `create_cylindrical_box` | `BrepPrimitives.CreateCylindricalBox` |

[Pinned SolidCore observations](../../tests/Reference/sector_solids.solidcore.json)
cover the sector and tilted-end factories, including exact and near-full
cone turns, a horn torus, and an uncapped cone apex. The TUnit replay
compares topology and area and volume after a Record round trip. It
checks matching trim parameters and sampled lifts, mesh coverage, and
mesh closure for the regular solids.
[TUnit replay](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SectorSolidParityTests.cs)

Its additional comparisons cover seven angular sectors, six exact or near-full
angular bodies, and four tilted cones. They verify topology, oriented edge
loops, curve and surface samples within `1e-10` model units, and UV closure at
collapsed edges. They compare area and volume within `1e-4` relative error for
embedded closed fixtures, including integration of the tilted spline wall and
its two caps. The near-full spindle is compared by topology and geometry. The
native negative-radius spherical sector, partial spindle, and tilted capped
apex rejection cases are also asserted.
