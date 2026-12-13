# Face chart refinement

Set `RefineSurfaceInterior` on `BrepTessellationOptions` to refine a
curved face by constrained Delaunay triangulation in its UV chart.
This option also refines planar faces when `MaximumEdgeLength` is set.

```csharp
var options = new BrepTessellationOptions(0.01, Math.PI / 9)
{
    RefineSurfaceInterior = true,
    UseFaceSizing = true,
    MaximumInteriorPointsPerFace = 20_000,
};
var mesh = BrepTessellator.TessellateAll(record, options);
```

The metric uses parameter speeds sampled on the modeled surface.
Faces with a finite length target use the fastest sampled speeds in
each direction, including samples inside the trim bounds. Other curved
faces use the mean speeds. Explicit planes use their parameter axis lengths.
Each chart loop constrains the triangulation. Distinct chart points
on a periodic seam or along a collapsed trim can refer to one spatial
mesh vertex. Hole interiors remain empty. A shared boundary span is
held while the face's triangulation changes.

A face with a finite length target starts with an equilateral lattice
in the scaled chart. Rows are spaced by √3/2 of the target side and
alternate by half a side. A seed must lie inside the trim loops by
even–odd parity and be at least half a side from the trim segments.
Its position on the surface must also be at least 0.8 sides from each
shared boundary sample and previously accepted seed in model space.
If scanning would exceed 200,000 candidates or the whole lattice cannot
fit the face's point budget, the adaptive pass starts from the shared
boundary. The point budget covers both seeds and subsequent insertions.

Refinement inserts the surface point at a triangle's centroid when
the sampled chord error or applicable normal spread is too large.
It also inserts midpoints on unconstrained sides when their sampled
error or their length exceeds its target. The interior side threshold
is 1.5 times the active face length. The facet-angle criterion applies
where the centroid deviation exceeds one thousandth of the chord
tolerance. These checks sample the surface and measure the displacement
to the chord point at the same interpolated parameters.

`BrepMesh.FaceRefinementLimits` reports residual errors and limits on
the retained triangles. Point budgets, round limits, parameter
resolution, held boundary samples, and structured grid thinning can
limit refinement. The final measurement uses the emitted spatial
positions of the boundary samples.

A limited structured face reports the deviation along the surface normal
at the centroid and edge midpoints of each retained triangle. If the
surface has no regular normal at a probe, the report uses distance to the
surface point. An unevaluable probe is counted once per incident triangle.
`IsWithinChordTolerance` requires every probe to be measured and the
maximum error to be within `ChordTolerance`. A budget or grid cap can be
reported even when that check succeeds. `GridThinning` records the initial
U and V line counts before and after reducing the raw subdivision grid.
The adaptive constrained route reports its same-parameter spatial deviation
and can also report a length or turn criterion above its limit.
[Pinned Rust reports](../../tests/Reference/face_refinement_reports.solidcore.json)
cover both chord tolerance outcomes, missing shared probes, and grid caps.

## Preparing surface parameters

`TessellationSurfaceChart.Create(surface, domain)` prepares an exact
evaluator for a portable surface and maps its original trim coordinates
with `MapParameters`. Planes, splines, and placed revolutions use their
original parameter order. Cylinders and cones use a linear meridian
over the supplied height range and map `(angle, height)` to
`(-height, angle)`. Spheres and tori use exact rational quadratic
meridians with spans of one quarter turn. The torus includes the tube
phase and the map preserves whole turns in lifted trim coordinates.
The reversal of the meridian preserves the surface's natural normal.

`TessellationSurfaceChart.Create(face)` uses the plane or spline that
owns the face's trim coordinates. Analytic labels describe the geometry
and can coexist with an independently parameterized spline. Structured
mesh evaluation follows the authored support. The [pinned Rust captures](../../tests/Reference/tessellation_surface_chart.solidcore.json)
compare mapped parameters, positions, first partial derivatives, and
normals for the supported record variants.

## Retaining available mesh geometry

`BrepTessellator.TessellateAvailable(record, options)` samples the source
edges and checks each face's trim against those shared spatial samples.
A trim may deviate from its edge by the greater of ten times the chord
tolerance and `1e-6` model units, plus the edge's recorded tolerance.
An unevaluable trim or a larger deviation refuses the face. An edge
that cannot be sampled refuses all incident faces. An independent wire
edge can fail while the body mesh is retained.

`BrepMesh.UnmeshedFaces` reports the source face and, where relevant,
the failing edge. `BrepMesh.UnsampledEdges` identifies failed wire edges.
The edge sample array keeps an empty slot for each failed edge, and the
retained triangles keep their original face IDs. The method requires
coherent topology references and throws if a body has faces and all of
them are refused. Use `Tessellate` or `TessellateAll` for strict callers.

[Pinned SolidCore captures](../../tests/Reference/partial_tessellation.solidcore.json)
compare retained area, face counts, and edge slots for a displaced trim,
an invalid shared interval, and bad wire intervals or projective weights.

## Sampled boundary intersections

An adaptive loop with fewer than three samples requests midpoints on
its spatial spans before triangulation. A lens between two shallow
arcs can start with two coincident chords. The extra samples recover
the lens and appear on every incident face of the shared edges.

The adaptive tessellator checks constrained charts before triangulation
and after a shaping round changes shared samples. It locates crossings
and interior endpoint projections on sampled UV chords, including
periodic copies. Chords with a common spatial endpoint, collinear
overlaps, and chords incident to poles are omitted from the repair.
On a periodic face, the first check uses the nearest copy of each chord
end before any synthetic seam is introduced. The split still references
its original spatial span. [Pinned Rust events](../../tests/Reference/boundary_chord_events.solidcore.json)
check the ordered target and other spans, endpoint identifiers, and fractions
for ordinary and lifted boundaries.

Each detected fraction becomes a candidate parameter on the shared edge.
The first face to report an event on a pair of spatial spans sets the parameter
for all incident faces. Reversed trims map their fractions into the
edge's own parameter order. A split near an endpoint is retained if the
parameter and evaluated position are distinct. The planner rebuilds the
charts after inserting the samples, for at most 16 consecutive rounds.

When edge subdivision reaches its round or parameter limit, contact
repair can insert another edge's nearest boundary point as a shared
sample. Its model-space projection must lie strictly inside the crossing
chord and within the chord tolerance. A same-loop contact may only
reverse a portion whose twice-area divided by its perimeter fits that
tolerance. On a face that uses both edges, the snapped sample takes
the source node's parameter coordinates or its nearest periodic copy.
All incident faces share the new mesh vertex. The planner refuses a
face whose crossings persist after up to eight snap rounds.

## Winding periodic charts

Face refinement can mesh a periodic wall bounded by separate winding
loops, such as a cylinder with two circular rims. Consecutive trim ends
on the same branch are aligned by whole periods, and the explicit
closing parameters measure each loop's winding. A cut through the
largest gap in the periodic parameter between sampled sites defines one period of the
chart. Each loop copy is clipped to that strip. Crossing pairs on the
two cut lines determine where the face occupies the seam, including when
a hole intersects the cut. Both seam copies use the same mesh indices.
The seam sampler divides each occupied interval using the active size and
chord criteria, with a total of up to 4,096 nodes including both ends of
that interval. It also runs when the caller leaves interior refinement
disabled. Interior evaluation wraps into the spline's active domain.
[Pinned Rust seam samples](../../tests/Reference/periodic_seam_sampling.solidcore.json)
compare winding and stations for both directions, a cut through a hole,
lifted charts, and the node limit.

At a crossing, the managed planner solves the trim parameter on the
cut and inserts it on the original shared edge. All incident faces use
that sample when the plan is rebuilt. SolidCore's pinned clip interpolates
a point along the meshed boundary chord. In the capped-cylinder fixture,
its wall and caps leave six open spans at the two cut endpoints. The C#
mesh has zero open spans and retains the two original edge IDs. The
generated cut is part of the mesh, and the input B-rep is reusable.

The cut accepts consistent winding in one periodic direction with up
to one net turn per loop.

For closed loops, the planner selects the largest chart contour and
moves each other loop to the periodic copy whose bounding midpoint is
nearest to it in each closed direction. The move happens after pole
opening and keeps the existing boundary vertex indices. A winding
face continues to place holes by clipping its periodic copies to the
cut strip.

### Opening a boundary at a pole

When two spatial trims meet at a pole, the collapsed parameter can
differ on the incoming and outgoing trims. The managed chart retains
each endpoint value and connects the two copies of the same vertex.
In a hemisphere, this closes the chart where the full-turn rim has
shifted one seam use by a period. It also works when the loop starts
at the pole.

When a loop retraces one meridian between two poles, its two runs can
have the same authored longitude. The planner moves one run by a
period in the direction that gives positive chart area, then splits
each pole into chart copies. Each pair reuses its original topological
index, and the meridian keeps the same samples on both sides. Pole ring
evaluation wraps the periodic coordinate back into the active domain.
Two distinct meridians keep their authored width.

## Model-space triangle shaping

```csharp
var options = new BrepTessellationOptions(0.01, maximumEdgeLength: 2)
{
    MinimumTriangleAngleRadians = 25 * Math.PI / 180,
};
var mesh = BrepTessellator.TessellateAll(record, options);
```

`MinimumTriangleAngleRadians` enables face refinement and shaping on
planar and curved faces. It accepts a positive angle through π/6. The
separate facet turn rule controls differences between surface normals.
An explicit side length sets the length target for planar faces. A
caller can additionally use `UseFaceSizing` for curvature-driven sizes.

Shaping flips unconstrained sides whose opposite model-space angles
sum to more than π and whose replacement diagonal preserves the chart
orientation. It projects the circumcenters of sharp, long, or off-surface
triangles onto their support surfaces. Periodic projections are unwrapped
near the triangle's parameters before the chart walk. The walk rejects
collapsed and crowded insertions and detects encroachment on constrained
sides.

An encroached side on a spatial B-rep edge requests its parameter
midpoint. Requests from either trim orientation identify the same edge
span. All incident faces receive the same new vertex through the shared
edge sample sequence. The managed planner rebuilds the mesh after a
round of edge splits, for at most 16 rounds. `FaceShapingLimits` records
the smallest retained angle and reasons that prevented further shaping,
including acute trim corners and regions narrower than the chord tolerance.

### Pole caps

The shaping path detects collapsed isocurves along the trim, with
one classification per sampled isocurve and reach. The face reach is
the largest tolerance of an incident vertex on a collapsed isocurve,
limited by its chord tolerance. Other boundary samples within that
reach join the pole run. A ring connects the regular
boundary nodes on either side of a pole run. Slots on the ring follow
equal steps of model-space turn about the pole, with quarter-point
chord checks. When the ring needs to move closer to the pole, it
requests intermediate parameters on the incident shared edges. Cone
caps also use the ring's sampled sag to tighten that request before
adding more chords.

The cap triangles are fanned separately from the rest of the chart.
Copies of one pole reuse its topological vertex, including at a
periodic seam. A ring side can be halved inside the face when its two
fan halves preserve the requested pole angle. If it cannot be halved,
shaping can place the candidate outside the ring side's encroachment
lens. The face point budget covers ring nodes and further insertions.

`VertexRecord.Tolerance` is an optional version-1 field in model units.
An omitted value reads as zero. Conversion preserves it through the
kernel and back to JSON. Affine transforms scale positive tolerances
by an upper bound on the spatial stretch, while an exact vertex stays exact.

| Pinned SolidCore behavior | Managed evidence |
| --- | --- |
| `cdt.rs::refine_sag` | A bilinear saddle with a rectangular hole and a triangular trim on an inflected cubic support are compared with the fixed Rust planner. TUnit measures chord error at the triangle probes and checks hole incidence and the inflected mesh's triangle areas. |
| `sag_refinement_across_an_inflection_ends_without_slivers` | The C# fixture uses the upstream cubic control coordinates with triangular trims. It checks bounded growth and the ratio of area to squared side length. |
| `sag.rs` held-boundary residual and capped refinement | A zero point budget retains the initial mesh and reports the measured error. A displaced shared sample remains fixed and is reported separately. |
| `cdt.rs::{lattice_scanned,scan,Clearance}` | The upstream equilateral lattice regression runs on a planar sheet with a rectangular hole and different U and V scales. TUnit verifies the expected grid, nearest-neighbor distances, shared boundary incidence and area. All retained lattice sites in this fixture match the pinned Rust mesh. A one-point budget exercises the adaptive fallback. |
| `mesher/mod.rs::{fastest,mesh_seeds}` | An oblique chart tests the removal of seeds that crowd in model space. Its retained seeds and mesh area agree with the pinned Rust output. A saddle test checks a site computed from the fastest sampled derivatives. |
| Shared chart nodes and collapsed boundary spans | A periodic cylinder and a doubly periodic torus match SolidCore's welded topology and measured area and volume within the test tolerances. The cone retains a single apex. |
| `mesher/mod.rs::split_thin_loops` | Two shallow quadratic arcs initially fit the same single chord. TUnit compares the recovered lens area and triangles with the pinned Rust planner. The joined variant checks that both spans of the upper arc are used on each incident face. |
| `tangle.rs::events`, `mesher/mod.rs::crossing_parameters`, and `edges.rs::insert_crossings` | A quadratic outer edge and a rectangular hole initially intersect in the sampled chart. The repaired arc samples, open edge count, and hole area match the pinned Rust planner. TUnit also checks reversed shared edge incidence, an interior split less than one millionth along a chord, periodic copies, and pole exclusion. |
| `mesher/mod.rs::{snap_touches,touch,inside_out}` and `edges.rs::snap` | A diamond hole touches a straight edge with quartic parameterization. Rust and C# share the vertex at the same slot in the edge sample sequence and agree on mesh area, open edge count, and Euler characteristic. TUnit also checks reversed shared incidence, near-end projections, and the geometric limit on reversed loop portions. |
| `seam.rs::{drift,cut,clip,seam_nodes}` | A capped cylinder with its seam edge removed tests both periodic axes, all rim spans, outward winding and sampled deviation. Area and volume are compared with pinned pinned SolidCore. A separate cylinder sheet checks that a cut through a hole leaves its interior empty. |
| `mesher/mod.rs::holes_beside_outer` | The pinned Rust geometric mesher and TUnit compare a cylindrical sheet whose hole spans a quarter turn, with its trim coordinates authored in two different periods. TUnit checks hole coverage, open boundary incidence. Separate tests move a torus hole on both axes and retain a sphere hole after polar opening. |
| `mesher/mod.rs::{open_at_pole,open_pole_to_pole,polygons}` | A sphere and an open hemisphere retrace one meridian with the same authored coordinates. Loop rotations, shared meridian incidence, a single mesh vertex per pole, and the area of a lune exercise the managed chart construction. |
| `shape.rs::{Mesh::flip,shape,encroaches}` | Oblique affine charts verify the selected diagonal and the addition of circumcenter sites against pinned SolidCore. A zero budget and an acute trim corner exercise the shaping diagnostics. |
| `a_box_on_the_mesh_path_keeps_its_angle_and_its_side` and `two_faces_splitting_one_side_put_one_node_on_its_edge` | The 20×10×5 box meets the explicit side and 25° angle targets. A 4×1×1 box verifies that each encroached long edge gets one midpoint shared by its two faces. Both verify closed topology against pinned SolidCore. |
| `a_cylinder_wall_on_the_mesh_path_is_shaped` | The radius-10, height-20 cylinder meets the upstream 20° wall acceptance threshold and preserves welded rim and seam incidence. Its area and volume are compared with both pinned pinned SolidCore v1.0.2. |
| `chords_moved_by_the_shaping_rounds_are_untangled_on_the_mesh_path` | The original rivet sheet from the pinned submodule meshes with all six faces. The C# test checks increased shared edge sampling after shaping, exactly two incident triangles on every shared span, closed orientation, and positive facet orientation against the analytic supports. Area, signed volume and Euler characteristic are compared with the pinned Rust mesh. |
| `pole_caps`, `cap_ring`, and `cap_fan` in `mesher/mod.rs` | Both poles of the radius-10 sphere and the apex of a cone match SolidCore's fan counts and angles. TUnit checks welded incidence and the sampled distance of the caps to their analytic surfaces. The whole sphere meets the upstream 20° mesh threshold. |
| `a_pole_run_at_two_points_is_fanned_evenly`, the small-ring and folded-run cases, and `shape.rs::split_ring` | TUnit checks one-time chart coverage, positive winding, reuse of one pole position, and rejection of folded or incomplete fans. A separate case checks that a guarded ring split updates both incident triangles and keeps the trim region intact. |
| `a_sliver_narrower_than_its_pole_reach_meshes_on_the_mesh_path` | The fixed Rust probe meshes the complete 459-face tapered-text fixture and captures the controls, vertex tolerances and mesh measurements of face 330. The managed test meshes that face as a sheet with an explicit collapsed trim. It compares its area and Euler characteristic and checks consistent winding and the incidence of every boundary span. A focused ring test distinguishes a vertex outside pole reach from a pole vertex and verifies the chord cap. |

[TUnit refinement cases](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceChartRefinementTests.cs)
and [TUnit shaping cases](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceTriangleShapingTests.cs)
and the [Rust probe](../../tests/Reference/SolidCore/src/mesh_refinement.rs)
use the same explicit surface and trim fixtures for their geometric
comparisons. The baseline target controls lattice pitch, while a local
size field can tighten the spacing required around a candidate. The skewed
fixture compares the managed seeds with the vertices on the same grid
in the Rust mesh, which can add points during subsequent shaping.
The managed sliver regression uses the source face's geometry with
independent edge samples. The pinned Rust probe includes the adjoining
faces of the source solid. The [boundary intersection cases](../../tests/TedToolkit.Geometry.Tests/TessTests/BoundaryChordRepairTests.cs)
and [contact cases](../../tests/TedToolkit.Geometry.Tests/TessTests/BoundaryTouchTests.cs)
use the same probe for both hole fixtures.

The [rivet sheet case](../../tests/TedToolkit.Geometry.Tests/TessTests/SolidCoreRivetSheetTests.cs)
reads the complete compressed input from the pinned checkout. Its fixture
reader preserves the full set of trims, radial uses, modeled domains and
vertex tolerances. It writes a linear spline over each original line
interval to represent unbounded native line parameters in the managed
record. It retains the rational forms and circle and cylinder labels.
The Rust probe measures the export mesh at the same chord tolerance and
target angle. Comparisons use topology and geometric measurements.

## Mesh corner normals

Set `IncludeCornerNormals` on `BrepTessellationOptions` to obtain one
normal triple per emitted triangle. Each corner uses its face's chart
parameters, including wrapped periodic parameters and the face's
material orientation. Positions keep their shared indices, so a box
corner has one position and carries three distinct face normals.
Turning on normals preserves tessellation and index order.

First derivatives supply regular normals. A first-order pole uses the
mixed partial and the inward chart direction. At a higher-order pole,
each incident triangle supplies the approach direction for the
expansion of the cross product through order three. Rounding bounds from
the active homogeneous control net, de Boor evaluation, and the rational
quotient carry through each partial derivative and each cross product
coefficient. The first coefficient larger than its own bound determines
the limit. The managed evaluator uses separate binary exponents for
intermediate derivatives, so a large or small parameter span does not
force a conversion to double before normalizing the limit. If no
coefficient determines a direction, the corner uses the area-weighted
sum of the incident triangles on its own face. A vanished sum reports a
null normal. `BrepMesh.PoleNormalFallbacks` gives the source face, welded
vertex, singular chart coordinates, and reason for using the facet sum.
The report also identifies cases where the sum supplied a unit normal.

[Corner normal tests](../../tests/TedToolkit.Geometry.Tests/TessTests/MeshCornerNormalsTests.cs)
compare fixed Rust results at the box crease, cylinder rim, and sphere
and cone poles. Directional cases compare second- and third-order
spline poles, including strongly anisotropic parameter scales, while a
fourth-order case checks the facet fallback. The internal partial
evaluator also compares a signed homogeneous net with a near-zero
evaluated weight, including refusals when the weight cannot be certified
nonzero. The rivet sheet checks that computed corner normals agree with
the winding of every triangle.

[Pinned planner reports](../../tests/Reference/tessellation_diagnostics.solidcore.json)
check that the second-order patch needs no fallback and the fourth-order
patch reports one at the origin. The mesh keeps the shared pole index and
can carry distinct exact limits at its corners.

### Directional spline normals

`BSplineSurface` and `HomogeneousBSplineSurface` expose
`TryClassifyCollapsedIsocurves` and `TryEvaluateNormalAlong` for the
complete active isocurves. The classifier tests their homogeneous control
rows and uses a finite control hull if all weights share a sign.
A mixed-sign row can still certify a constant projection. For a
nonconstant mixed-sign row at positive reach, separated samples can
certify motion, and an inconclusive test returns false. A direction
selects the corresponding one-sided span at an interior knot. The
normal query returns its leading order with the unit normal.

`TryClassifyCollapsedIsocurve` accepts a subrange along the varying
axis. It clips the subrange to the active domain and considers controls
from the spans the interval crosses. At a discontinuous trim limit it
uses the in-range endpoint value for witnesses of motion. Tess shares
the classifier for its cached whole-isocurve queries.

[Directional normal regressions](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/DirectionalNormalsTests.cs)
compare positive and negative weights, an approximately coincident cone
row, a degree-five row with four vanishing derivatives, near-zero-weight
refusals, and a positive-width interval on a partially collapsed row
with pinned Rust. They also verify closed-form quarter-turn normals,
both sides of a knot, disjoint intervals, and the clipped limit at a
discontinuity.

### Off-range spline pole classification

`PeriodicSplineSurface3d.TryClassifyCollapsedIsocurvesNear` wraps closed
axes and snaps endpoint rounding. For an open-axis excursion, it
computes a model-space movement bound from the control points of the
end-span derivative strip. Bernstein growth extends the bound outside
each span. The classifier subtracts twice the movement bound from the
supplied reach before classifying at the nearest point of the knot
range. A query whose bound consumes the entire reach returns false.
The affected control strips require a common positive weight.

Spline boundary extent and parameter-curve queries use the same classifier.
[TUnit off-range
tests](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/NearCollapsedIsocurvesTests.cs)
replay pinned Rust regressions, including representative parameters from the
`278_moon_buggy` and `291_tork` STEP files. A quadratic patch independently
verifies the displacement bound when both axes are outside.

### Polynomial derivative strips and trim repair

`PeriodicSplineSurface3d.TryGetPolynomialPartialBound` bounds a first
partial on a fixed isocurve or a transverse interval, including a
specified continuation of the end spans. It uses the derivative control
hull on the range and Bernstein growth for the continuation.

`TryConstrainParameterCurve` clamps polynomial or positive-weight
rational UV controls to the active rectangle of an open polynomial
support. It keeps the degree, knots, and weights and returns an upper
bound on model-space displacement. The bound budgets the U move at the
old V first, followed by the V move at the updated U. A move whose bound
exceeds the tolerance returns false. A curve already in range can be
returned unchanged.

[Strip and trim repair regressions](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/PolynomialTrimBoundsTests.cs)
compare both axes, higher speed beyond an end span, movement at a
two-axis corner, and the overflow refusal with pinned Rust. They also
check sampled displacement for a rational pcurve and use a repaired
curve in loop recovery.

### Rational support trim repair

`TryConstrainParameterCurve` also repairs a trim on a variable-weight
surface when it overruns one axis. The affected strip is bounded by
controls within the curve degree of a moved control. Its continued
knot spans are converted to Bézier form so their weight controls and
rounding bounds can certify a positive denominator. The derivative
bound is refined by subdivision, includes the effect of differences
in weight, and carries an allowance for shifting the net before
the calculation.

[Rational strip regressions](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/RationalTrimBoundsTests.cs)
use the two corner faces from the pinned STEP regression, including
their translated forms. Managed tests also sample both axes of a
multispan strip and verify displacement when span length times weight
exceeds the double range. The scaled arithmetic can keep a nonzero
bound in that case. The query refuses two-axis overruns on a
variable-weight support, a knot jump along the move, and a continued
weight that cannot be certified positive. [STEP spline sheet assembly](step-exchange.md)
applies the repair for each authored occurrence on an open spline chart.

### Directional normals on placed revolutions

`PlacedRevolutionSurface3d` offers the same directional normal query for
line and spline profiles, including signed homogeneous splines. It
propagates profile rounding bounds through rotation and placement up to
fourth-order partials. The angle stays in radians, and a closed profile
wraps in its original parameter units. Exchanging the profile and angle
axes reverses the normal. For mirrored placements the normal follows the
inverse transpose of the placement, as in SolidCore.

The isocurve classifiers measure reach in the placed coordinates. A
profile query can clip its interval to bound the controls supporting the
trim. An angular query uses a bound for the full circle. A singular or
uncertifiable placement, an unresolved profile weight, or an unsupported
profile causes refusal.

[Placed revolution regressions](../../tests/TedToolkit.Geometry.Tests/SurfaceOfRevolution3dTests/PlacedDirectionalNormalsTests.cs)
compare the regular cone and its pole, swapped and mirrored placements,
closed profile wrapping, signed weight refusal, angular reach, and a
clipped profile against pinned Rust. TUnit checks the inverse-transpose
normal against a closed-form cone normal and checks a rotated axes case.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture mesh-refinement --output .reference/mesh_refinement.solidcore.json
TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE="$PWD/.reference/mesh_refinement.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/SurfaceChartRefinementTests/*'
TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE="$PWD/.reference/mesh_refinement.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/SurfaceTriangleShapingTests/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/PoleCapTests/*'
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture pole-reach --output .reference/pole_reach.solidcore.json
TEDTOOLKIT_POLE_REACH_SOLIDCORE_REFERENCE="$PWD/.reference/pole_reach.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/PoleReachTests/*'
```
