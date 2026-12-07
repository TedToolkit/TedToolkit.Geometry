# Non-manifold linear sweeps

## Whole-body sweep

`Brep.TrySweepPlanarBody` sweeps the exterior topology of an affine-planar
B-rep along a displacement. It finds the existing outline, moves connected
groups of back faces across that outline, and sews ruled walls to both ends.
`Brep.TrySweepPlanarBody` also sweeps free wire edges into sheets and
isolated vertices into wire edges. The result includes a union of the
swept faces, sheets, and rails.
`Brep.GetSweepSilhouetteEdges` exposes the existing exterior outline for a
parallel view. It includes free sheet boundaries and excludes wire edges.

`Brep.TrySweepBody` also finds outlines in the interior of curved faces.
It clips paired spatial and UV curves to the face, splits the support's
trimmed region, and sweeps the new shared edges. Axial cylinder views divide
the periodic seam at mid-height. A spherical contour can reach a pole at
an interior point of the collapsed UV boundary. The split retains one
spatial pole vertex and adds the necessary UV trim sectors.

The [pinned SolidCore comparisons](../../tests/Reference/whole_body_sweep.solidcore.json)
cover four directions for a box, a planar sheet, a wire edge, an isolated
point, a disjoint box and wire, and a parallel-edge refusal. The diagonal box
and perpendicular sheet sweep enclose material and pass strict Record
validation. Grazing directions can create overlapping
faces in a single exterior region with zero material volume. A closed
overlapping shell can fail strict validation in both libraries. The negative-Y
box case also ports `a_stitched_sweep_keeps_a_glue_whose_region_nesting_fails`
from `solidcore/tests/issue_1937_bottle_sweep.rs`.

The curved cases include axial, oblique, and transverse sphere sweeps and
cylinders at several heights. They check the sewn geometry and topology,
Record exchange, and adaptive tessellation of portable results. A transverse
cylinder whose outline includes a tangent parallel to travel is refused.
The spline cases cover a trimmed bowl, a bowl with a hole, and the same
surface in a remapped UV chart. They retain the traced contour and the
boundary cuts through both ends of the sweep.

### Intersections with swept sheets and rails

Intersecting swept sheets are divided at the face contacts. Affine planar
pieces use a planar arrangement. Transverse curved pieces use paired
spatial and UV sections. The union keeps the fragments in void and imprints
their boundaries on the primary body before sewing. Material-covered
fragments and coincident affine planar fragments are absorbed. A ruled
sheet can also be absorbed when corresponding rectangles on the primary
faces cover its entire trim domain. The correspondence pairs verified
overlaps of the projected profiles and intersects their ruling intervals.
For a rail, curve contacts bound the intervals to classify. A retained
endpoint can attach at an existing vertex, at a split edge, or at a new
face vertex loop.

The [pinned SolidCore comparisons](../../tests/Reference/whole_body_sweep.solidcore.json)
include covered sheets, coincident contacts, crossing and attached sheets,
and rails on and through planar and spherical solid boundaries. Curved
sheet cases include an offset cut, a cut along an existing spherical sweep
seam, a spherical cap cut, and a cylindrical sheet crossing planar walls.
A disjoint curved case shares part of the primary body's bounding box.
Coincident cases cover a circular wire swept along the wall of a swept
sphere in either direction and two native refusals for a swept cylinder.
When a circular or arc wire sweeps onto the cylindrical wall of a swept
sphere from its starting side, the union clips the covered axial interval
and sews the remaining strip to the equator. A sheet with boundary-only
equator contact also sews to the body. Independently parameterized shared
rims carry spline UV trims whose lifts are bounded over the full edge
interval. The recorded overlap crossing the terminal equator is refused.
Rail cases include a shared pole and an off-axis face vertex loop. The
overlapping box case has two degenerate side fragments in the native
result. The managed arrangement keeps the positive-area fragments and
matches the spatial edge spans, vertex sites, area, and material volume.

## Selected topology

`BrepPrimitives.CreateNonManifoldLinearSweep` translates explicit selections
in a B-rep. Construct a `BrepSweepSelection` with typed face, edge, and vertex
IDs from the same immutable snapshot. The method returns a new snapshot for
a nonempty selection. Direction is normalized before applying the signed
distance. An empty selection returns the supplied snapshot.

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var selection = new BrepSweepSelection(box, faces: [new(1)]);
var body = BrepPrimitives.CreateNonManifoldLinearSweep(box, selection, new(0, 0, 1), 5);
```

With stitching enabled, a selected exterior face becomes the base of a new
bounded region. An adjacent existing material region shares the original
face as an interface. Adjacent selections share the wall generated from
their common edge. A selected edge outside the selected face boundaries adds
a two-sided sheet. A selected vertex outside the selected edges adds a wire
edge, exposed through `BrepShell.WireEdges`. Swept rails reuse collinear
straight edges already incident to the source vertex and split them at a
sweep endpoint when required. With `stitch: false`, output faces are detached
two-sided sheets and output wires belong to separate exterior shells.

The ruled walls use spline supports with trims associated with intrinsic
edge intervals. Analytic circular edges retain their angular domain.
A parameter map projects each angular point onto the rational spline
section, so evaluating the trim and then the wall recovers the spatial edge.

The selection checks its owner and index bounds. Geometry and topology are
built in private storage and published together as a result. A selection
from another snapshot is rejected, including one from the input snapshot
when the caller passes a sweep result as the new source.

`Brep.TryTranslateEdgeAsSheet` builds a detached sheet from one trimmed
source edge. Its result identifies the original and translated profiles,
the rails for the source vertices, and the unit normal at the original
start. A closed source joins both uses of its single rail. The two profile
edges inherit the source edge tolerance, and each rail inherits its
vertex tolerance. The sweep refuses a displacement at or below twice an
incident tolerance and a direction parallel to a source tangent anywhere
on the active interval. The [pinned Rust comparisons](../../tests/Reference/translated_edge_sheet.solidcore.json)
include a clipped rational edge, a circular seam, and both sides of the
incident-tolerance threshold.

`Brep.TryTranslateVertex`, `Brep.TryTranslateVertexAsSegment`,
`Brep.TryTranslateEdge`, and `Brep.TryTranslateFaceSupport` return detached
geometry. The terminal edge retains the source parameter units, and the
terminal face support evaluates in the original UV chart. The face operation
uses the model tolerance. [Pinned SolidCore comparisons](../../tests/Reference/sweep_end_geometry.solidcore.json)
cover the inclusive tolerance boundary and trimmed rational edges, including
negative weights.
The selected-face sweep uses the same transform for terminal supports. The
terminal cap retains an authored affine plane and its modeled UV chart through
Record exchange.
