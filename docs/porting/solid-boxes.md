# Solid boxes

`BrepPrimitives.CreateBox(frame, length, width, height)` uses the frame origin
as its minimum corner. Its sides follow the local X, Y, and Z axes. It
constructs six planar faces with eight vertices and twelve shared edges.
Each rectangular face carries its affine plane in the local face chart. Face
intersections can use the plane of a rotated box directly. Each face also
exposes the bounded bilinear spline form for consumers that need it.

`BrepPrimitives.CreateCylindricalBox(frame, height, innerRadius, outerRadius,
startAngleDegrees, endAngleDegrees)` constructs a solid with an axial bore.
The frame origin is at the bottom center. Height runs along positive Z and
angles run from X toward Y. A partial sweep has six faces with two radial
end faces. A sweep within `0.0001` degrees of a full turn uses the frame's
X direction for the seam and has four faces with two annular caps. A
larger oversweep, an invalid angle interval, or an invalid dimension
raises `ArgumentOutOfRangeException`.

```csharp
using TedToolkit.Geometry;

var ring = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity,
    height: 10, innerRadius: 2, outerRadius: 5,
    startAngleDegrees: 0, endAngleDegrees: 360);
var manifold = ring.IsManifoldSolid;
```

The exterior and bounded regions each have one shell. Their face uses share
faces and have opposite orientations. `Brep.IsManifoldSolid` checks for a
bounded region and four loop edge uses per edge, counting both sides of each
face. On each full cylindrical wall, the seam edge appears twice with
opposite traversal directions and different UV curves. Each annular cap has
an outer rim and a hole with opposite UV winding.

The cylindrical supports are exact rational B-splines built from quadratic
arcs and linear axial extrusion. Their circumferential spline coordinate
spans zero to radius times sweep in radians, with rational parameterization
within each segment. The outer wall uses U for this coordinate and the
inner wall uses V. All faces carry explicit UV trims. Annular caps use
frame-aligned, model-unit UV domains with bounds `[-outerRadius, outerRadius]²`.
The native annular cap support uses a fitted square chart. The reference
comparison checks cap planes and oriented boundaries in model space.

## Pinned source and acceptance

[The rotated-box reference](../../tests/Reference/coincident_line_preclassification.solidcore.json)
uses SolidCore's box, rotation and translation APIs on the tilted operand of
`wr_619_union_solid_leak.rs`. The managed test compares the six analytic supports,
edge and vertex counts, full validation and volume. It also compares plane and
spline evaluations at the center of each face chart.

```sh
dotnet run --project build/Geometry.Reference -c Release -- current --fixture coincident-line-preclassification --profile release --output .reference/coincident_line_preclassification.solidcore.json
```

## Historical box fixtures

| Native entry point | Managed entry point |
| --- | --- |
| `SmApiCreateBox` and `SmPrimitiveCreation::CreateBox` | `BrepPrimitives.CreateBox` |
| `SmApiCreateCylindricalBox`, `SmPrimitiveCreation::CreateCylindricalBox`, and `sm_CreateFullCylindricalBox` | `BrepPrimitives.CreateCylindricalBox` |
| `SmBrep::IsManifoldSolid` and `SmEdge::IsManifold` | `Brep.IsManifoldSolid` |

The native probe executes the original `TestSmCreateBox`, including all
failure and snapping cases. One TUnit test replays that entry point. It
also compares translated and oblique placements, a 150-degree sector, and
an oblique 285-degree sector. The eight manifold fixtures are matched by
geometry and incidence, with a `1e-10` absolute model-space tolerance.
The test checks directed loops, physical and UV edge correspondence, and
both regions. It integrates the actual top boundary to compare cap area
and perimeter to closed-form values. The resulting solid area and volume
are compared against `SmBrep::ComputePreciseProperties` within `1e-4`
relative error. General mass-property calculation is tracked separately.

At start angle `15°` and sweep `359.9998°`, the native interface returns
success without a bounded region for the two measured scales. With height
10 and radii 20 and 50, the native body has six faces, five vertices and
seventeen edges. At 100 times that size it has four faces, eight vertices
and eighteen edges. Both native results report zero volume. The managed
factory assembles the shared edges by construction and returns a closed
six-face sector at both scales. The same TUnit test checks this difference
and verifies the managed loop closure, cap area and perimeter.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateBoxTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_SOLID_BOXES_REFERENCE` to the absolute
snapshot path before running the TUnit command.
