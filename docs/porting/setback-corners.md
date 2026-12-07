# Setback corners

SolidCore stops each selected round at a station away from the original
vertex. The six patches of a three-edge setback fill connect those sections
and the surrounding support faces. The managed implementation prepares the
stations, extracts the sections, and orders the supports and rounds for the
fill solver.

## Distances and support geometry

The distance rule offsets the two rails of each edge by
`radius × tan(normal angle / 2)`. The minimum setback is the farthest of
the two rail intersections on the adjacent faces. The default is the larger
of `1.5 × radius` and `minimum + 0.25 × radius`. This gives a starting
station for the fill solver. The final station can grow to satisfy the
convexity and containment certificates.

The corner matcher evaluates signed heights on planes, cylinders, cones, and
spheres. The normal points out of the material. Each rail end must match
one support within tolerance. The cycle starts with the first supplied round
and follows its support faces, recording across-parameter reversals.

The pinned cases compare the distances of orthogonal, skew, and four-edge
corners and the signed heights and normals of the supported face types.
They also check the refusals for an invalid radius, missing incidence,
collinear edges, unmatched or ambiguous rail ends, a branching cycle, and
an end beyond the retained rail domain.

## Round end sections

The end-section reader takes the homogeneous position and derivatives from
the spline span on the retained side. It standardizes the across parameter
by equalizing the two rail weights. The along-parameter jets use the mean
arc length of the rails. The cycle carries the original round index, the
support at the start of the side, and the across reversal.

TUnit compares the native G1 and G2 fill boundary positions and tangents
and the G2 normal acceleration. The fixtures change the face and round
order, vary the rail speed, and change the across weights without changing
the cylinder's geometry. Managed tests also swap the parameter axes and
exercise both retained sides of an interior knot.

The B-rep preparation path reads the source vertex's selected edges and
locates each station along its edge by arc length. It constructs the retained
rounds for supported straight and circular guide and face combinations. The
native executive probe follows `issue_2365_nxn_setback_corners.rs` and extracts
the round-to-fill boundaries from a checked box with an explicit setback.
The managed regression compares the sections from the sharp box in the
original and relocated placements.

## Spring curves on the support faces

Each spring joins two neighboring rail ends on the same support with a
pair of rational Bézier curves. The parameter plane turns the two
projected rail tangents into intersecting lines. The intersection is the
middle control of a quadratic in that plane. Lifting the quadratic gives
the two curves from the rail ends to their common base point.

The planar lift is quadratic. The cylinder and sphere use quartics, and
the cone uses degree six. The cylindrical lift fits the axial coordinate
as in SolidCore, preserving both end heights and derivatives. Each half
also carries two homogeneous tangent fields on the supporting face. Its
projected Bézier net is available when all projected weights are positive
and finite.

TUnit compares the native homogeneous control nets and tangent fields for
all four supports, including rigid relocations. Independent checks cover
surface membership, tangent planes, the shared base point, and agreement
between the curve's projected net and pointwise projection. The refusal
cases cover parallel and backward rail tangents, a nonpositive lift, and
antipodal rail ends. The planar B-rep preparation test also compares the
springs generated from the selected edges using the pinned native
executive's measured rail ends.

## Boundary clearance and contained loops

Clearance uses positive-weight Bézier control hulls for each edge span.
The search tests separation by bounding boxes and along candidate
directions from the centroids and chords. If those bounds overlap, it
splits the wider curve and checks both halves. The managed implementation
encloses the arithmetic by outward rounding. It uses SolidCore's limits of
40 subdivisions per piece and 4,096 pairs. An exhausted bound or invalid
weight leaves clearance unproved.

The corner piece adds straight links across endpoint gaps and includes
each link's length in its clearance allowance. It checks every side and
link against the other edge. With the curves separated, the winding of
the projected sides about an edge witness determines whether the piece
contains that edge. B-rep preparation requires every other edge to be proved
clear and outside. The run of a circular source edge is restricted to the
station with outward-rounded Bézier controls.

The boundary also includes the traces that join the source edge stations to
the rail ends on each support. These are intersections of the plane normal to
the edge at its station with the support face. A planar section or ruling is
represented by a line. The general quadric section uses a rational quadratic
whose middle control is the intersection of the endpoint tangents. Its
weight comes from the intersection of the support with the line through the
chord midpoint and middle control. Parallel endpoint tangents that fail the
line test leave the trace unresolved.

TUnit compares rational-arc and line clearance with the pinned
`on_face.rs` cases. It also checks both windings of the planar top-face
piece from `issue_2343_curved_setback.rs`. The pinned executive refuses
the bore at the requested setback, names a shorter setback that leaves
it out, and accepts the twin with the bore outside. The managed regressions
compare those decisions on the rational boundary and on the swept D-prism
itself. The accepted case has straight and circular guides. The regressions
compare its round end sections in the original and relocated placements.
The curved section tests use pinned analytic plane intersections of a
cylinder, cone, and sphere, checking both membership and endpoint tangency.

## Quadratic solver for the fill

The fill's convexity constraints become lower bounds on linear combinations
of the free control heights. The dual active-set solver minimizes a strictly
convex quadratic in those heights. It starts at the unconstrained minimum,
adds the most violated row, and removes active rows when their multipliers
would turn negative. It checks the original rows before returning a proved
contradiction. The result distinguishes a solution, a proved contradiction,
an undetermined solve, and a non-positive-definite Hessian.

The stored and generated constraint paths both admit at most 2,000 rows
per batch. They break violation ties by stable source slot and use the
same solver. The curved path adds a dot-product rounding bound when
scanning constraints and retains the active set between batches.

TUnit compares outcomes, solutions, and work counters with the pinned Rust
solver. The cases cover a coupled Hessian, a departing active constraint,
strong and weak contradictions, non-positive definiteness, a one-ULP bound,
and skipped or tied slots across two batches. The Rust probe reads the
pinned solver source directly.

## Convexity certificate

The certificate represents the homogeneous Bézier control net and its
partials in bivariate Bernstein form. Four determinants give scaled
curvature numerators `L`, `M`, `N`, and the orientation of the patch's
projection along the corner axis. When controls move along that axis,
the curvature numerators are affine in the free heights and the
orientation term is fixed. The implementation reuses the determinants'
minors and the binomial factors of repeated products.

The certificate needs the projection orientation to keep one sign and the
signed curvature matrix to stay positive semidefinite on the patch. It
checks both diagonal terms and `L N − M²` using Bernstein control bounds
and up to six subdivisions per parameter direction. A failed check
returns the first uncertified patch. A planar seam whose two outer
control columns lie on the same support plane has zero `L` and `M`
along the seam by construction.

TUnit compares the products coefficient for coefficient, checks the
ordered subdivisions, and compares the affine curvature determinants
on a rational patch with five height variables. It also reconstructs
the curvature values independently from the Cartesian surface partials.
The certificate comparisons cover a convex bowl, reversal of a chart,
a planar tangent seam, a saddle, a negative determinant with zero
diagonals, and a projection fold. The tests repeat the geometric decisions
after rigid placement.

## Sector constraints

The solver substitutes the particular solution and free height directions
into each affine curvature polynomial, raises the polynomials to a common
degree, and splits each patch in both parameters. It checks each coefficient
matrix along 16 directions over a half turn and across each adjacent pair.
An additional direction is included when a seam forces the curvature matrix
to be singular there. Each active row is normalized by its largest coefficient.
Rows with no effective free height are left to the final certificate.

The streamed row source keeps the order of patches, pieces, coefficients,
and direction pairs. Its inexpensive scan skips a row only when a rounding
bound proves it satisfied. The scan falls back to the normalized row close
to the inward margin and when normalization may underflow. The same pieces
can carry the stricter inward margin of the curved fill.

TUnit compares the stored and streamed constraints against the pinned Rust
implementation and checks which row slots are materialized. One test uses
the constraints to solve a quadratic programme for a movable Bézier patch
and passes the resulting patch through the convexity certificate. The folded
projection regression checks that no constraints are built for that fill.

## Planar G1 patch construction

The graph is constructed in a local frame at the least-squares intersection
of the support planes. It orders the round jets around the corner and
points them toward the fill. Each pair of neighboring rails determines a
spring base point and cross derivative. Their projections, centered and
scaled, form the domain of the shared height polynomial.

The outside patches use cubic Hermite data between the round sections and
that height polynomial. The inside patches compose the same polynomial
with bilinear charts over the projected polygon. Plane equations enforce
the support seams. Complete-pivot elimination gives the particular height
coefficients and the free directions. The solver minimizes the integrated
second-derivative energy over the sector constraints and accepts a patch
set after the Bernstein convexity certificate. It tries degree nine first
and returns the lowest certified degree starting at three.

The pinned tests compare the selected degree, all six patch positions and
first derivatives, the fixed affine projection, and tangent continuity
between the patches and at their plane supports. They exercise permuted
and reversed round charts and build the managed fill from selected box
edges in the original and relocated placements.

## Insertion into a planar solid

`ExactRoundBuilder.TryInsertPlanarSetback` applies constant radii to the
complete ring of straight edges incident to a selected vertex, at a common
explicit setback. The affected host faces have convex planar boundaries.
At each far cap the round section must fit between two surviving straight
edges.

Each exterior fill loop follows five edges because its inner boundary is
split at the spoke. Each interior loop uses four edges. Adjacent faces
share the same spatial edge and each has its own exact UV trim. The
attachment replaces the sharp corner's boundaries with the retained
rounds, splits the two new spring sides at their base, shortens surviving
edges at the caps, and traces opposite orientations in the two shells.

For equal and unequal box radii, the pinned native executive provides the
closed solid's topology, fill corners, surface area, and volume. TUnit
checks these values after a Record round trip, tests every trim lift, and
tessellates a closed welded mesh. The cases include reversing the edge
selection after rigid placement.

## Setback definitions in Record

The planar G1 solid stores a definition with each of its setback patches.
The definition records the planes, the retained rounds in their original
charts, the end parameters, and the selected patch index. The record also
keeps the authored spline that supplies the trim chart.

During import the converter rebuilds the complete fill. It checks how far
the patches extend past the planes and certifies each authored spline
against its designated patch. When a control hull exceeds the containment
tolerance, Bernstein subdivision tightens the bound on the rational
surface. A swapped or reversed chart is retained when its surface still
matches. Identical fill definitions in one B-rep share the reconstruction.

TUnit rebuilds the pinned executive's planar G1 records for an outer and
an interior patch and compares the decisions for changed controls, a moved
station, a moved support plane, and invalid indices and tolerances. The
closed managed solid retains its definition through JSON and a reflected
uniform scale. The reloaded spline still uses the saved trim chart.

The planar G2 record path rebuilds and certifies fills with uniform or
mixed convexity at the rounds. Curved fills and procedural STEP
definitions remain open.

## Automatic planar setback selection

The overload of `ExactRoundBuilder.TryInsertPlanarSetback` with an inferred
distance builds each modeled round as a linear extrusion of a rational
circular arc. The same G1 graph solver certifies each candidate. The
search starts from the per-edge rule distances, reserves a quarter radius
of room at each far end, and checks scale factors from 1 to 2. When the
original distances fail and doubling passes, integer bisection checks the
thousandth grid in at most twelve attempts. The returned scale certifies
and its immediate predecessor fails when the scale exceeds 1. Global
monotonicity across the grid is unproven.

Seven pinned Rust cases cover unequal radii, scaling, concavity, an
individually capped edge, and failure when all edges are capped.
TUnit compares the selected scale and attempt count and asserts the
upstream budgets for quadratic solves, row materializations, retained
rows, and active-set steps. Floating-point differences can change the
exact work counters. An independent test verifies the selected grid
point and its predecessor. The pinned fillet executive also rounds a box
with three unequal radii. The public managed overload agrees on each
round's station and the vertex, edge, and face counts of the closed solid.

## Planar G2 patch construction

The planar G2 path uses a regular polygon for the interior map. Its
outer patches have quintic Hermite rows against each round and the
interior map. Plane constraints hold the face columns in their support
planes. The solver chooses the first interior degree from five through
nine that meets the constraints, minimizes bending energy by Householder
QR, and verifies a strict, consistent normal direction over each patch.

For G2 continuity against circular rounds with G1 continuity against the
planes, the boundary jets use the circular end section in a canonical
chart. TUnit checks that varying the speed along the rails and changing
the rational parameter across the rails preserve those jets. The tests
compare all six fitted patches with pinned Rust for circular, recharted
circular, and eased sections. Incompatible sections and face orders are
refused.

The eased G2 fixtures also replay the pinned procedural Record rebuild
for a boundary and an interior patch. TUnit verifies the authored chart
after JSON round-trip and matches the native rejection of an altered
control.

### G2 insertion into a planar solid

`ExactRoundBuilder.TryInsertPlanarG2Setback` rebuilds the selected edges
as exact high-order rounds and attaches the certified fill to the host.
The overloads take either an explicit distance or per-edge rule
distances capped by the available room. The section shape weight can be
supplied or chosen by equal area. Record keeps the G2 fill definition and
the exact spline forms of its retained rounds.

The pinned fillet executive supplies complete boxes for three cases.
The cases use an explicit equal-area section, an explicit fixed
shape weight with unequal radii, and automatic distances with unequal
radii. TUnit compares trim loops, area, volume, and welded mesh closure
after a Record JSON round-trip. It also checks normal curvature at the
round joins, the two flat support seams, and refusal at distances
before the rail meeting point or beyond the host edges.

The attachment currently requires straight guides, convex planar face
boundaries, and a corner whose selected edges share one convexity.
Attaching fills at mixed-convexity corners remains open.

### Easing circular rounds

`ExactRoundBuilder.CreateEasedRound` aligns the two round forms along
their rails and in the source's across-rail chart. It refines both forms
to matching bases and multiplies each rail span by the quintic Bernstein
law with coefficients `0, 0, 0, 1, 1, 1` or their reverse. The target
retains full weight past the transition. Positions and first and second
derivatives agree with the source and target at the respective ends.

The pinned Rust fixture covers ramps in either direction, ramps at both
ends, different source and target knot vectors, transposed and reversed
charts, polynomial input, an empty ramp sequence, and four incompatible
requests. The managed tests compare the full control nets and evaluate
the geometry at the ramps and across the shared rails.

`ExactRoundBuilder.TryInsertPlanarEasedSetback` uses the same exact form
to attach a G2 fill to circular rounds on a planar host. The order-two
target uses shape weight zero and the native cubic Hermite weight scale
`1 / sqrt(minimumWeight * maximumWeight)`. That scale determines the
eased surface because the interpolation uses homogeneous coordinates.
The closed box agrees with pinned Rust on topology, retained-round
geometry, the six fill patches, and mass properties. The area comparison
uses a relative tolerance of `1e-8`, and the measured relative difference
is about `3.1e-9`. TUnit also checks the welded managed mesh after JSON
exchange and refuses an ease that reaches the far end of the guide.

Support for curved rail easing and a host edge eased at both ends by two
corners remains open.

## Kept faces at a mixed-convexity corner

Each support plane takes its containment rule from the rounds on either
side. If those rounds have the same convexity, containment is measured
against the entire plane on their common side. If their convexities
differ, the fill must clear the kept region on the support. Its two
adjacent rail tangents bound that region. A Bernstein subdivision can
also prove clearance using the strict cross derivative along a spring
half or the tangent at the base point where the interior patch meets it.

The pinned step fixture has two convex rounds and one concave round.
TUnit compares all six patches, verifies their containment after a
reflection, and checks that either half-space alone would reject the
original fill on a mixed support. Moving an interior patch into either
kept region gives the same unbounded failure as pinned Rust. Moving a
patch across the uniform support gives a finite bound above tolerance.
The boundary and interior G2 Records rebuild and retain their authored
charts, and a modified interior control point is rejected.

## Curvature and containment on curved supports

`ExactRoundBuilder.CertifySetbackConcavity` checks a negative lower bound
on the signed normal curvatures of a single-span patch tangent to its
supports at the two V boundaries. The certificate blends their analytic
normal fields and clears the rational denominators of the first and
second fundamental forms. Bernstein bounds check the two diagonal terms
and determinant of the resulting curvature inequality. It reports a
certified bound, a negative witness, or an inconclusive result.

`ExactRoundBuilder.GetSetbackRoundEndCurvature` uses the first two jets
of the round at its circular section on the retained side. It brackets
and bisects a curvature bound over the entire section. The pinned torus
fixture reaches its least circumferential curvature in the middle of
the section. Tests also cover a transformed and reversed round, straight
circular rounds, and sections with a noncircular or turning normal field.

The curved containment certificate evaluates each support's implicit
form in Bernstein coefficients. At a tangent boundary it removes the
known second-order zero after checking the two discarded columns
against the form's rounding scale. The pinned tests cover cylinder,
sphere, and cone contacts, a patch tangent to both a cylinder and a
plane, a patch crossing a bore, and a patch touching a bore with a
nonzero transverse slope. Curved G1 fills use these certificates when
rebuilding a recorded patch.

## Curved G1 boundary and projected rows

The curved G1 construction works in a frame centered on the retained
rails. The circular end sections supply the position and first
derivative rows. Each half of a spring curve on the support is
reparameterized to match its round at the rail and to give unit
weights at the other end. The reparameterized support partials provide
the tangent directions for the adjoining column. The curvature bounds
are indexed in the caller's original support and round order.

The outer-patch rows interpolate between the retained round and the
projected interior edge. The shared height polynomial determines the
two rows at the interior edge. The center columns have independent
height variables. The spring columns keep their exact rational curves.
The adjoining columns use the support partials to enforce G1
continuity, match the round at the first two rows, and constrain the
interior height at the last two rows.

The interior patches share a height polynomial evaluated over each
bilinear sector. The solver eliminates the coupled seam heights,
minimizes surface bending and control-net variation, and solves
against the shifted curvature inequalities. Each candidate is
checked for folds, concavity, control-net reversals, and support
containment before it is returned.

The pinned probe exports all six solved patches for the unequal
D-prism, the knife edge beside a concave cylindrical wall, the
spherical corner, and the conical countersink. TUnit compares the
selected degree, patch positions and first partials, and checks
tangency at the outer and inner seams. Boundary regressions compare
the projected controls, weights, and height constraints, including
a replay of the D-prism after translation.

The Record and Convert modules preserve the analytic support
definition and material side through JSON. An existing planar record
represents the plane with the same point and normal fields. Curved G1
records rebuild and recertify the fill before accepting the stored
patch.

### Automatic preparation from raw curved edges

On each support, the station rule solves where the two rolling-ball
contact curves cross. It projects both ball centers back to their
original guides with a normal-plane solve and measures the resulting
stations by arc length. Each edge takes the larger of its two
limits. The automatic rule fits the nominal distances inside the
available room and certifies the fill on the resulting round sheets.
If the first fill fails certification, the fallback tests up to
twice the nominal distances and bisects on the thousandth grid.

The raw D-prism and knife-edge TUnit cases construct the unrounded
B-reps, select their incident edges, and compare the minimum
distances, available room, selected stations, circular sections,
and direction toward the corner with the native executive. They
also compare the solved outer patches and refuse requests before
the rails cross. The recorded cases certify at their nominal
distances. The fallback growth of a curved corner still needs a
differential case that exercises it.

At the remote end of the D-prism, the straight round and the toroidal
round meet along a miter. Horizontal sections intersect a line in the
straight round with a circle in the toroidal round. The branch is
selected from the remote guide vertex, and the angle in the straight
round gives a regular parameter where both rounds meet the top plane
tangentially. From the miter's end at the planar wall, a second trace
follows the wall to the cylindrical support. Both spatial splines have
matched UV trims on their two faces. The last rational span of the
toroidal chart is continued past the raw guide end using an angular
bound on the intersection. This preserves the original chart coordinates.
Along the round-to-round trace, the toroidal section radius grows at
least as fast as the straight section moves across the top plane.
If the straight rail crosses the top rail circle, the trace can
reach a wall at or beyond that circle's radius.

TUnit constructs the rounds from the original sharp edges and compares
both traces with the paired native edges, in their original placement
and after a rigid transform. The construction covers the perpendicular
wall case in which the straight round reaches the wall before the
toroidal round reaches its cylindrical support.

### Sections on a conical corner

The raw half frustum combines a planar diameter, a straight conical generator,
and a circular rim. The generator's offset intersection is curved. Preparation
traces the contact branch on the two signed offset supports, clips the circular
round definition at the setback station, and certifies its spline form. Along U
the resulting round starts at the setback and runs away from the corner.

The conical contact can be outside the plane normal to the original generator
at the station. The face piece joins the actual contact and sharp station
with a conic in the closest section plane containing both points, then applies
the existing boundary clearance checks.

[The half-frustum regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ConicalPreparation.cs)
compares the original guide distances, end sections, and rail directions with
pinned SolidCore and certifies the fill from the prepared C# rounds.

For insertion on this half frustum, the caller supplies both rim segments
with the same radius. Each segment keeps its own support chart, and both
round faces use the same cross-section edge at their common seam. The
diameter round's remote cut follows the torus up to the cone rail and
continues along the cone. The generator round meets the bottom cap in
a transverse section. A sign change and monotonicity of homogeneous heights
certify one cap intersection at every cross-section parameter.

[The closed half-frustum regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ConicalInsertion.cs)
compares the retained trim geometry and the closed solid with pinned Rust.
It also checks Record exchange, area and volume, and welded mesh closure.

### Insertion on a spherical corner

The spherical fixture has two circular rims and one straight edge at the
corner. The selection includes a fourth edge that continues one rim across
the sphere's periodic seam with the same radius. The two round faces share
one rational section at that seam. The continuation and the remaining
rounds meet the plane at the base of the solid.

Both trims of the shortened sphere seam stay on the retained face. A
projected rail uses the periodic copy inside that face's parameter range,
and a collapsed trim joins the two chart sides at the pole. The
[spherical insertion regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.SphericalInsertion.cs)
compares stations, retained curves, per-face area, and volume with
[pinned SolidCore](../../tests/Reference/setback_spherical.solidcore.json).
It also checks the trim lifts, Record exchange, and welded mesh closure.

### Insertion into a curved solid

`ExactRoundBuilder.TryInsertCurvedSetback` builds a closed solid from the
unrounded B-rep. It clips the rounds' contact rails at the actual end
sections and uses the fitted UV trims on both sides of each new edge.
At the D-prism's remote corner, this replaces the original straight
and circular top edges with the clipped rails and shortens the
surviving upright edge. The concave D-pocket uses the same construction
at its floor. Its upright round replaces the corner of the inner loop
at the opening while the outer loop keeps its original trims and
traversal. At the knife edge, each round ends on a planar cap.
The toroidal end uses the factored tangent-plane section to
keep the trace regular at contact with the cylindrical rail.

The attachment keeps the original support charts and surviving
spatial curves. It reconstructs their loops with the clipped edges,
round rails, and spring curves, then sews the nine boundary edges
of the certified fill. TUnit starts from each unrounded solid,
compares each retained edge with its pinned Rust counterpart, and
checks closed topology, trim lifts, Record exchange, area, volume,
and a watertight Tess mesh. The same checks run with reordered
selection after a rigid transform. The D-pocket regression also
checks that the cavity remains connected to the exterior and
that the material under its floor remains solid.

The overload with a supplied setback uses that arc length along each
original guide. It computes the retained rail cuts before solving
the fill. A station at the remote miter or beyond it leaves no
rail to attach to the fill. The boundary clearance checks also apply
to the inner loops of bored faces.

SolidCore's reported setback of 3.233 builds on the original D-prism.
On the shallow prism, the straight top rail is cut at a distance of
`6 + sqrt(15)` from the corner. The overload that reports a distance
limit projects the remote endpoints of each affected rail pair onto
their original guides and measures the arc length from the setback
corner. It reports the limiting guide and distinguishes a remote cut
from exhaustion of the original guide's length. It reserves 1000 times
the stored edge tolerance, or twice the operation tolerance for an
exact edge. Edge tolerances survive Record exchange and scale with the
body's linear map.

With the original edge tolerances, both C# and Rust report 9.862983 at a
request of 10.5 and 11.99 at a request of 13. The rail value closes the
solid. Retrying at the guide value still encounters the shorter rail.
The tests also check 9.85 and the exact collapse distance at default
tolerance. The bored prism closes at the native 7.5 setback.

For a face boundary limit, the two halves of each spring must clear
the other edges of the support by the operation tolerance plus each
edge's stored tolerance. A separate winding and boundary check decides
whether the corner piece holds another edge or loop. The reported
limit includes the support face and its obstructing edge.

The fit first brackets clear and blocked stations on the thousandth
grid, starting where every rounded edge reaches its minimum setback.
It halves the final bracket to the operation tolerance and reports
the tested clear end. Trials build the rounds and test their boundary
curves. The fill is solved when the reported distance is submitted.
The centered and offset bore regressions compare the native reason
and distance, then verify solid closure at the returned distance
and refusal one tolerance farther along.

A request before the crossing of the adjacent rails reports the
largest crossing distance and its guide. A curvature restriction
belongs to the complete corner. The diagnostic search tries twice
the requested distance and bisects the thousandth grid for the
first certified scale. Each trial places new end sections, checks
the remote rail cuts, and checks the fill with a rounding margin.
The reported distance also passes the guide and face checks and
forms a closed solid with the retained faces.

This path covers one circular and two straight guides with the documented
remote end layouts. A cap may have an inner loop at a pocket or bore.
Other support pairs and cap geometries still require their own end cuts.

The six patches can form a B-rep sheet with shared inner edges and
authored UV trims. On the D-prism and knife edge, the sheet sews to the
three retained native rounds at their end sections. TUnit checks the
radial edge uses, trim lifts, and exchange topology. Subdivided or
reversed spline trims keep their parameterization when written to
the record.

The pinned probe also exports each native solid after removing its
six fill faces. The managed fill closes the nine boundary edges
against this prepared shell at the setback's matching tolerance.
TUnit checks that each sewn edge joins a retained face and a fill
face, measures the trim lifts, and compares vertex, edge, and face
counts, area, and volume with the original closed native solid.
The Record round trip keeps the solid closed and Tess produces a
watertight mesh with the native Euler characteristic. A translated
opening beyond the matching tolerance is refused.

- [Setback distance and incidence rules](../../src/TedToolkit.Geometry/SetbackCorner.cs)
- [Homogeneous end sections](../../src/TedToolkit.Geometry/SetbackCorner.EndSections.cs)
- [B-rep preparation](../../src/TedToolkit.Geometry/ExactRoundBuilder.SetbackPreparation.cs)
- [Minimum stations on curved supports](../../src/TedToolkit.Geometry/SetbackCorner.CurvedDistances.cs)
- [Raw curved B-rep preparation regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.CurvedPreparation.cs)
- [Remote round and wall intersections](../../src/TedToolkit.Geometry/ExactRoundBuilder.SetbackMiter.cs)
- [Remote miter regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Miter.cs)
- [Curved solid attachment](../../src/TedToolkit.Geometry/ExactRoundBuilder.CurvedSetbackInsertion.cs)
- [Raw curved solid insertion regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.CurvedInsertion.cs)
- [Curved setbacks limited by face boundaries](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.FaceLimits.cs)
- [Rational face parameter plane](../../src/TedToolkit.Geometry/SetbackFacePlane.cs)
- [Spring construction](../../src/TedToolkit.Geometry/SetbackCorner.Springs.cs)
- [Curve clearance](../../src/TedToolkit.Geometry/SetbackBoundaryClearance.cs)
- [Corner piece and winding](../../src/TedToolkit.Geometry/SetbackCornerPiece.cs)
- [End-section traces on supports](../../src/TedToolkit.Geometry/SetbackSectionTrace.cs)
- [Dual quadratic solver](../../src/TedToolkit.Geometry/SetbackQuadraticProgram.cs)
- [Bivariate Bernstein operations](../../src/TedToolkit.Geometry/BernsteinTensor.cs)
- [Patch convexity certificate](../../src/TedToolkit.Geometry/SetbackPatchConvexity.cs)
- [Sector curvature substitution](../../src/TedToolkit.Geometry/SetbackSectorConstraints.cs)
- [Streamed sector rows](../../src/TedToolkit.Geometry/SetbackSectorRows.cs)
- [Planar graph domain](../../src/TedToolkit.Geometry/SetbackGraphBoundary.cs)
- [Curved graph boundary](../../src/TedToolkit.Geometry/SetbackCurvedBoundary.cs)
- [Curved patch projections and height variables](../../src/TedToolkit.Geometry/SetbackCurvedPatchRows.cs)
- [Curved patch G1 adjoining columns](../../src/TedToolkit.Geometry/SetbackCurvedAdjacentColumns.cs)
- [Curved graph solve and certification](../../src/TedToolkit.Geometry/SetbackCurvedGraph.cs)
- [Curved boundary regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.CurvedBoundary.cs)
- [Prepared shell closure regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.PreparedShell.cs)
- [Affine graph model](../../src/TedToolkit.Geometry/SetbackGraphModel.cs)
- [Affine plane constraint solver](../../src/TedToolkit.Geometry/SetbackAffineSystem.cs)
- [Planar graph solver](../../src/TedToolkit.Geometry/SetbackPlanarGraph.cs)
- [Planar G2 fill](../../src/TedToolkit.Geometry/SetbackHahnFill.cs)
- [Canonical circular end sections](../../src/TedToolkit.Geometry/SetbackCorner.GeometricSection.cs)
- [Planar setback search](../../src/TedToolkit.Geometry/SetbackScale.cs)
- [Setback patch topology](../../src/TedToolkit.Geometry/SetbackPatchTopology.cs)
- [Planar solid attachment](../../src/TedToolkit.Geometry/ExactRoundBuilder.SetbackInsertion.cs)
- [Planar containment certificate](../../src/TedToolkit.Geometry/SetbackPlanarContainment.cs)
- [Kept-face certificate](../../src/TedToolkit.Geometry/SetbackKeptFaceCertificate.cs)
- [Setback construction](../../src/TedToolkit.Geometry/SetbackCornerSurface3d.cs)
- [Setback surface records](../../src/TedToolkit.Geometry.Record/SetbackCornerSurfaceRecord.cs)
- [Setback conversion](../../src/TedToolkit.Geometry.Convert/SurfaceConverter.SetbackCorners.cs)
- [Pinned native probe](../../tests/Reference/SolidCore/src/setback_corner.rs)
- [Native spring probe](../../tests/Reference/SolidCore/src/setback_springs.rs)
- [TUnit regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.cs)
- [Spring regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Springs.cs)
- [Clearance regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Clearance.cs)
- [Curved section and D-prism regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Sections.cs)
- [Curved setback lower-limit regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ShortLimits.cs)
- [Pinned quadratic solver probe](../../tests/Reference/SolidCore/src/setback_qp.rs)
- [Quadratic solver regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackQuadraticProgramTests.cs)
- [Pinned certificate probe](../../tests/Reference/SolidCore/src/setback_certificate.rs)
- [Convexity certificate regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackPatchConvexityTests.cs)
- [Pinned sector constraints probe](../../tests/Reference/SolidCore/src/setback_sectors.rs)
- [Sector constraints regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackSectorConstraintsTests.cs)
- [Planar graph regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Graph.cs)
- [Closed setback solid regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Insertion.cs)
- [Setback Record regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Definition.cs)
- [Automatic setback regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Scale.cs)
- [Planar G2 and Record regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Hahn.cs)
- [G2 solid insertion regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.G2Insertion.cs)
- [Round easing](../../src/TedToolkit.Geometry/ExactRoundBuilder.Ease.cs)
- [Round easing and closed-solid regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Ease.cs)
- [Curved setback curvature APIs](../../src/TedToolkit.Geometry/ExactRoundBuilder.SetbackCurvature.cs)
- [Curved support containment](../../src/TedToolkit.Geometry/SetbackCurvedContainment.cs)
- [Curved support regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.Curvature.cs)
- [Kept-face and mixed Record regressions](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.KeptFaces.cs)

## Release performance measurements

The measurements use the `ToothSectionRelease` test assembly with SHA-256
`255F545ED01D3045D94C8D0CFE596C401C96FB2C28E2C53586A0BD4C024FF015`.
Each case ran in its own TUnit process with the managed EventPipe sample
profiler. Elapsed time measures the whole process during concurrent repository
verification. Sample counts describe managed stacks attributable to the selected case.

### Concave-fill lower limit

The [concave-fill lower-limit case](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ShortLimits.cs)
passed in 18m 22.645s elapsed. Of 51,050 attributable samples, 50,872
(99.65%) landed in geometry construction, the limit search or certification.
Topology accounted for eight samples, test fixture setup and assertions for
148, and other insertion work for 22. The largest single stack, with
23,778 samples, was the quadratic program called by the growth bisection
in setback preparation. [Quadratic program](../../src/TedToolkit.Geometry/SetbackQuadraticProgram.cs)
[Setback preparation](../../src/TedToolkit.Geometry/ExactRoundBuilder.SetbackPreparation.cs)

### Conical seam insertion

The [conical-frustum seam case](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ConicalInsertion.cs)
passed in 31m 05.734s elapsed. Of 81,999 attributable samples, 55,528
(67.7%) came from the checks that perform Record exchange, measurements
and tessellation. The largest stack in that phase had 46,534 samples in
the quadratic solver called by `BrepConverter.ReadFace` while recertifying
the setback fill on Record readback. Geometry construction and
certification during insertion accounted for 26,324 samples (32.1%).
Five samples landed in topology attachment, rebuilding or validation
during insertion. [B-rep Record readback](../../src/TedToolkit.Geometry.Convert/BrepConverter.cs)
