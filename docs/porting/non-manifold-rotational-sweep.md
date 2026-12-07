# Non-manifold rotational sweeps

`BrepPrimitives.CreateNonManifoldRotationalSweep` revolves faces, edges, and
vertices from a `BrepSweepSelection`. The selection belongs to the supplied
immutable snapshot. The method normalizes the axis direction. A negative
angle follows the equivalent positive rotation about the opposite axis.
Zero angle and empty selections return the supplied snapshot.

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 5, 5, 5);
var side = new BrepSweepSelection(box, faces: [new(4)]);
var swept = BrepPrimitives.CreateNonManifoldRotationalSweep(box, side,
    axisPoint: default, axisDirection: new(0, 0, 1), sweepDegrees: -60);
```

Vertices on the axis stay fixed and axial edges generate no face. Other
vertices trace rational quadratic circular arcs. Revolved walls share
those arcs and their start and end sections when stitched. Rims on curved
source faces keep their intrinsic parameters through their UV trims.
The stitch pass reuses matching endpoints and edges, splits straight
source edges at landing endpoints, and partitions circular orbits at
existing vertices. The full-turn route omits the terminal face and uses
closed orbit loops for swept disks and annuli.

The source face becomes an interface when a sweep closes a new region on
its exterior side. The native coplanar case leaves the original solid
region and adds two-sided faces. The pinned inward case reassigns the
original bounded shell to the exterior. With `stitch: false`, the
generated faces and wires are in detached exterior shells.

`Brep.TryRevolveEdgeAsSheet` revolves one trimmed edge in a detached
sheet. Its signed angle is in radians. The result identifies both profile
boundaries and the orbit of each moving endpoint. A full turn usually
has a shared profile seam. A full disk is bounded by a single orbit. When
the source profile is closed, its endpoints share an orbit. The regular
sheet path uses an exact tensor-product revolution and checks the UV
trims against the resulting boundaries. A profile can touch the axis at
an endpoint or a tangent point. A profile that crosses the axis is refused.

`Brep.TryRevolveVertex` returns the corresponding circular arc. It tests
axis incidence against the greater of the vertex and model tolerances.
The [pinned Rust fixtures](../../tests/Reference/revolved_edge_and_vertex.solidcore.json)
measure boundary roles, positions, face orientation, and tolerances.
The sheet tests exercise Record exchange and adaptive Tess meshing,
including a collapsed side and both parameter copies of an annular seam.
The annulus is also checked against its exact area.

`Brep.TryRotateVertex`, `Brep.TryRotateEdge`, and `Brep.TryRotateFaceSupport`
return detached terminal geometry using signed radians. A full turn retains
the vertex and edge geometry with the effective tolerance. It produces no
separate terminal face support. [Pinned SolidCore comparisons](../../tests/Reference/sweep_end_geometry.solidcore.json)
cover these cases, a stationary vertex, an axial edge, a trimmed profile,
and a partial rotation of a profile crossing the axis.
The selected-face sweep uses the same transform for terminal supports. Its
rotated affine cap retains the modeled UV chart through Record exchange.

## Native mapping and verification

| Native source | Managed API | Native test |
| --- | --- | --- |
| `SmApiNonManifoldRotationalSweep`, `SmRotationalSweepGeometry` and the selected route of `SmTopologySweep::DoSweep` | `BrepPrimitives.CreateNonManifoldRotationalSweep` and `BrepSweepSelection` | `TestSmNonManifoldRotationalSweep` |

One TUnit method maps to the native test, including invalid selection
handling via snapshot ownership. The same comparison covers the extra
pinned cases for inward, outward, and oblique axes, coincident endpoints,
axis entities, open and closed circular wires, full-turn walls, detached
pieces, and a revolved circular rim. The coaxial circular generator is
rejected before a result is published.

The comparison maps vertices and edges by geometry, checks oriented
edge loops and UV trim correspondence, and compares oriented shell
uses, regions, and wire ownership. Circular edge spans can have different
knot subdivisions. Their samples are matched against the bounded trace
in model space at `1e-10` tolerance. Detached coincident entities are
checked by geometry multiplicity and shell membership.

Whole-body silhouettes, general curved-edge imprint and stitching,
arbitrary inward or outward transitions within one selected face, the
full native curve self-intersection classification, and piecewise merge
remain open in Batches 07 and 08.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreateNonManifoldRotationalSweepTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_NON_MANIFOLD_ROTATION_REFERENCE` to the
absolute snapshot path before running TUnit.
