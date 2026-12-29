# STEP exchange

`StepPart21.Parse` reads decoded Part 21 text in the Record layer.
The exchange contains immutable header metadata and entity instances in
numeric ID order. Typed parameters retain their names, integers keep full
64-bit precision, and complex instance components keep file order.
Duplicate IDs retain the first definition and appear separately in the
order encountered.

Call `StepExchange.FindDanglingReferences()` to check reference targets
across the retained DATA instances before importing geometry. The scan
visits every component and nested argument and returns the owning and
missing instance IDs for each occurrence. Forward references and
references across DATA sections resolve against the same instance table.
The [pinned Rust comparisons](../../tests/Reference/step_reference_validation.solidcore.json)
include duplicates, repeated targets, and unsigned 64-bit IDs.

`StepHeader.GetDeclaredProtocol()` reads the first recognized schema in
the first sixteen `FILE_SCHEMA` names. It recognizes AP203 and AP214
aliases and resolves AP242 editions 1 through 4 from the identifier.
The result includes an informational warning for an unknown schema or
a missing or unrecognized AP242 edition. The geometry reader accepts
files with any of these declarations.

`StepGeometryReader` in Convert uses a selected representation context
to resolve millimeters per length unit, radians per plane angle unit,
and distance uncertainty. Missing units default to millimeters and radians.
`StepGeometryRecordReader` uses the resolved factors to read the authored
analytic definitions. It retains direction ratios, omitted axes, the original
vector magnitude and component factors, signed conic values, and the region
selection of a degenerate torus. In a 2D chart, it converts each coordinate
with that dimension's factor. A conic requires equal factors for both chart
dimensions. Repeated reads share the immutable curve for an instance and unit
pair, or the immutable surface for an instance.

Convert constructs normalized directions, orthonormal frames, and kernel
evaluators from these records. Line parameters retain the speed implied by the
STEP vector magnitude. Callers can supply a finite interval for an open conic.
The [pinned Rust observations](../../tests/Reference/step_exchange.solidcore.json)
include authored placements, analytic curves and surfaces, and an instance
shared by two charts with different units.

The unit reader follows up to four links in a chain of conversions.
In an ordered context, the last usable length or angle definition
sets that scale. An uncertainty with an unreadable unit uses the
context's length scale. A zero or nonfinite scaled uncertainty clears
an earlier value.

`StepEdgeParameters.Recover` queries the interval on the original
support without changing its parameterization. The returned parameters
follow the authored vertex order. They use radians for full circles
and ellipses and the original support parameters for lines, open
conics, and splines. Both endpoint gaps are available for downstream
tolerance decisions. For an open support the recovered parameter order
decides the direction. A contradictory same-sense flag is reported in
the result. For a closed support the flag decides the direction and
which end of its parameter interval represents the seam.

A closed spline edge crossing its seam or making a full turn from a
different vertex requires a restarted spline. The parameter query
reports that it cannot express this as a single interval on the
original spline. The STEP geometry reader can restart the support
when constructing imported edges.

`ReadEdge` derives an open conic's interval and direction from its
vertices. Parabolic edges use an exact quadratic that keeps the STEP
parameter. Hyperbolic edges use exact rational quadratics with knots
at the STEP parameters of their joins and rational parameters between
knots. Planar faces use exact projected spline trims on both kinds.

`ReadEdge` also bounds an explicit `POLYLINE` by projecting the edge
vertices into the original segment parameters. The edge retains the
polyline form when its interval stays in the original domain. A cut
across a closed polyline's seam uses a restarted degree-one spline
with the original parameter scale. A closed edge on an open polyline
can use the interval between two distinct passes through its vertex.
The importer rejects consecutive repeated points in topology supports
and applies the usual endpoint reach limit.

An exact circular spline can supply a circular label and a rational
quarter-arc chart during face assembly. The inferred arc must lie in the
part of the circle swept by the source spline, with at most one turn.
`ReadEdge` exposes the source spline and its parameter scale. Edges with
authored parameter curves keep the source spline chart throughout
assembly. A loop between two passes through a vertex can also use an
interval on a longer unrolled spline.

The general `ReadCurve` and `ReadSurface` entry points also read
[STEP splines and trims](step-splines.md),
[surface-associated curves](step-pcurves.md),
[sweeps and offsets](step-sweeps.md), and
[curve replicas](step-instances.md). `ReadPlanarFace` builds a single-face
B-rep sheet from edge or polygon loops on an explicit or inferred plane.

`ReadShell` accepts open, closed, and oriented shells. The faces may use
planes, tensor-product splines, cylinders, cones, spheres, torus rings,
horn or spindle tori, or placed revolutions. Planes retain their native chart. The analytic
supports use a bounded spline form with a label that retains the source
surface. Their trims are reconstructed from the spatial boundaries in
that form's coordinates. Both face families use the same edge and
vertex tables as spline faces.

A `CONICAL_SURFACE` can carry a zero or very small signed half-angle.
Use `ReadAnalyticSurface` to see the value as written. A face can use a
cylinder when its entire boundary stays within the file tolerance and the
loop does not enclose the apex. For a stack of offsets, the test applies to
the final radius. A cone stored in CADIR keeps its nonzero angle.

An imported open cone band can carry a rational curve with a quarter-turn
parameter on each closed rim. When you export a single-face sheet to
CADIR, the writer can recover both circular rims and the cone together.
If either label fails the geometric checks, the sheet keeps its spline
representation.

The [sweep and offset rules](step-sweeps.md) resolve circular extrusions
as cylinders and circular revolutions as ring tori during face assembly.
Line, polyline, spline, and conic extrusions use bounded tensor-product splines.
Analytic offset supports are resolved before the trims are rebuilt.
Noncanonical revolutions use bounded meridian profiles, with seam
completion at winding rims and collapsed profile ends.

`ReadSolid` reads a `MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, or `FACETED_BREP`. Each
closed shell is connected, and every edge has two occurrences. The reader
makes adjacent face uses consistent. It checks each shell's signed volume
estimate against the sum of the absolute face contributions. When the
estimate clearly supports the expected side, a consistently oriented
shell can keep its direction. Reversing a shell requires a certified sign.
An indeterminate optional check keeps the incidence-consistent direction.
A required repair can fail if the sign cannot be established.

The record has an exterior, one bounded
material region and one void region per cavity. A standalone
`ReadShell` retains its authored initial side after incidence correction.

`POLY_LOOP` reads a closed sequence of Cartesian point IDs. The reader
skips consecutive copies of an ID and an optional repetition of the
first ID at the end. Each pair of point IDs contributes one shared
line edge in `[0, 1]`. Loop directions follow the bound and face
orientations. A plain `FACE` uses a plane inferred from its boundary.
When a planar face has several unmarked bounds, the largest sampled
loop area selects the exterior before the exact planar trims are built.

`VERTEX_LOOP` retains an on-surface point bound as a point in the
record. A spherical face bounded only by pole vertices becomes a
full sphere with one meridian used twice. A missing opposite pole is
created on the analytic support. A conical or spherical cap with a
single rim winding once around an authored pole places a meridian at
the rim's start, then closes the chart with a singular trim at the pole.
Conical caps retain the authored pole vertex within the representation
uncertainty, while the meridian ends at the exact geometric apex.
A single winding rim with an unambiguous meridian also identifies the
missing pole of a spherical or conical cap.

When a spherical or conical face's boundary edge passes through a
pole inside the edge interval, the reader splits the edge at the pole
and propagates the pieces to every incident face. The new vertex is
placed at the exact pole and retains the required tolerance when the
curve differs by a small amount. Adjacent pcurves that meet at that
vertex on a collapsed isocurve are joined with a singular trim. A full
great-circle rim through both poles uses the directed rim's normal to
select the correct hemisphere. A sphere bounded by an authored
meridian retains that edge in both directions.

A sphere whose sole boundary retraces part of a meridian uses the
whole spherical chart. Exact circular extensions connect the path
to its missing poles. When the original chart has no meridian
along the path, the importer tries a chart with the path's start
at the north pole and its middle edge defining zero longitude.
It verifies the path on that meridian before extending it.

A placed revolution with both profile ends on its axis can also
be drawn as a slit. The importer finds its longitude and checks the
path against the corresponding profile isocurve. A spline with
closed U and two collapsed V ends uses the isocurve at its original
U knot boundary. Exact spline segments extend the existing edges to
both poles. The standalone spline face and shell readers assemble
the resulting closed shell as a separator between two regions.

For a spline closed in U, a nonwinding face that crosses the
original knot start moves the chart to the middle of its unused
period. A full-turn face with a repeated boundary edge starts
at that authored seam. A face that only touches the old start
keeps its chart. The restart splits each U control line and
appends the original head with its knots shifted by a full period.
Coordinate agreement is checked within homogeneous rounding, and
the paired boundary weights must agree to preserve blending across V.
Authored trims can be shifted by the same period without refitting.

A clockwise, nonwinding spherical rim can bound the complement of a
patch. The importer checks for a neighbor sharing an edge on the same
sphere with the same sense. It tries a chart whose north pole points
toward the rim's mean direction. When the rim winds once clockwise in
that chart, the face uses the south pole and a meridian seam. Both
faces retain the authored rim edge.

Before selecting seams, the importer looks for pairs of singly used
edges on the same two distinct topological vertices. A pair is
merged when its normalized support and active interval agree exactly.
Line comparison retains the authored parameter scale before
conversion to the record's unit-interval segment. Each occurrence
keeps its original STEP reference for authored UV trims. Groups of
three or more single uses retain their separate edges.

When two vertex declarations at exactly the same point bound a
circle or closed spline, the assembled edge uses one vertex and keeps
its full interval. Consecutive edge uses may also meet when their
tolerance balls overlap. The retained vertex's tolerance covers both
original points. Joins use the edge loop's authored traversal. Reversing
a bound or face use therefore keeps the same representative vertex, as
verified against SolidCore at an explicit uncertainty of 1e-7 mm. The
reader uses SolidCore's 1e-3 mm topology tolerance when the context has
no uncertainty. An authored edge with spatially distinct endpoints protects
those endpoints from a join, including when its definition has yet to be
read. `ReadEdge` exposes the authored vertex references.

The projected span defines a STEP line edge's direction. When an
endpoint would need more than 1 mm of vertex reach, a nondegenerate
line uses the segment between the authored vertices. Otherwise
the projected line and the authored vertex positions are kept.
A nonrounding endpoint gap raises the vertex tolerance to cover
1.5 times the measured distance. Circles and ellipses use angular
endpoint coordinates and reject gaps above the same reach limit.

Before that pairing, a folded wall can be removed when its single
loop contains two different copies of the same open edge and each
closed end edge stays within the file uncertainty of its vertex.
Point-sized end caps and affected inner bounds are removed with the
wall. Adjacent loops keep their other edge uses, and unused edge and
vertex records are discarded before building the shell.

An inner bound can be discarded when it follows the same chain of
edges out and back, every edge is exclusive to that bound, and the
face retains another bound. The test follows the cyclic order of the
oriented edges from the turnaround. It runs after duplicate-edge
pairing and preserves explicit outer bounds and independent point loops.

A ring-torus face bounded by clockwise, nonwinding loops can cover
the complement of patches. The importer checks for a same-sense
neighbor on the same torus. It measures the loops in both angles,
then places the longitude and tube seams within their widest clear
intervals. Two isocurves give the complete parameter rectangle.
The original loops become holes and share edges with the patches.
For a face with repeated authored circular seams, the chart is
turned to the longitude and tube angle of those seams.

Analytic faces whose boundaries supply their parameter rectangles
run through the shared quarter-grid alignment before UV recovery.
Coaxial faces can rotate together when they share a circular edge.
The edge's spline is then represented on the common grid so both
UV trims can use its original geometric circle with matching quarter
lines. An existing seam or wound plan fixes the affected face chart.
An edge incident to a spline face keeps its modeled interval for
that face's authored parameter curve.

After UV recovery, STEP loop directions are checked against the
face's parameter chart. Among closed trim loops, the largest enclosed
area selects the outer loop even when a smaller one was marked outer.
The outer loop runs counterclockwise and holes run clockwise.
A clockwise outer reverses the stored loop traversals and switches
the face side. An all-seam boundary retains its face side.
Each reversed occurrence keeps its original curve and parameter interval.

Two oriented loops sharing a single topological vertex in the same
UV chart can be walked as one. A component of these contacts joins
when its loop connections form a tree. The walk keeps the outer loop
when present and visits each adjoining loop before continuing at the
contact. Cyclic contacts, three or more passes at one vertex, and
contacts across separate UV branches retain their separate bounds.
`ReadSolids` and the body recovery methods report how many loops were
joined. When contacts remain, the note names the first affected STEP
face and its model-space contact point in millimeters. Additional faces
with retained contacts are counted in the same note. The notes follow
the result selected by feature-tolerance recovery.

On a `StepRectangularTrimmedSurface`, use `EvaluateNormal(u, v)` for the
STEP orientation. Reversing one sense reverses the normal. The same U and
V still evaluate the same point. For an offset, `StepOffsetSurface.Distance`
retains the file's signed distance in millimeters. Nested trims can change
which side a positive offset reaches.

For spline faces, inspect `ReadSolids` results through each imported body's
`Notes` and the tolerances on `Record.Edges`. Fitting a trim can increase
an edge tolerance within the fitting budget. A supplied trim with the
same gap can indicate a discrepancy in the file. The diagnostic counts
each affected edge once and gives the largest final tolerance in millimeters.

`BrepOperations.FindOutlineTouch` can inspect a reconstructed body or a
`BrepRecord`. It returns the first repeated vertex on a loop, vertex
shared by two loops, or vertex within tolerance of an edge on another
loop. A repeated use of the same seam edge is allowed. Geometric contact
uses the closest point on the edge's modeled interval and the sum of the
two entity tolerances. The result carries the face, loop and vertex IDs
and the contacted edge when applicable.
[Pinned Rust contact comparisons](../../tests/Reference/outline_contact.solidcore.json)
cover the import notes, ambiguous graph walks, the repeated seam, and
the bounded edge distance.

A ring torus whose sole boundary retraces a ring or tube circle uses
the whole toroidal chart. The importer closes a partial circle in
the direction of the slit and adds the perpendicular circle through
its start. It places the chart corner at that vertex and assembles
the boundary in increasing U along the first side and increasing V
along the second. The original edge intervals and vertices are retained.

Spline face assembly can close a near-coincident pair of clamped end
control lines before selecting a seam. A closure candidate must span
more than ten file tolerances across the direction being joined. When
exactly one direction qualifies, both lines take their homogeneous
mean, subject to the displacement bound. The bound combines half the
positional gap and the contribution of the weight change, scaled by
the control-net diameter and the least weight.

Spline face assembly repairs approximately collapsed clamped boundary
rows before seam selection and trim recovery. It prefers the incident
vertex with the smallest maximum distance to the row's controls when
that maximum is within the representation uncertainty. Otherwise the
row can collapse to its centroid within the same displacement bound.
Positive rational weights and knots are retained. An existing exact
row anchors any corner it shares with an adjacent repair. Rounding-level
poles, unclamped ends, and surfaces whose parallel control lines stay
within ten tolerances of their centroids require no repair.

Spline edges and supports can have short reverse steps in their
control polygons. Edge repair runs before bounding the spatial curve.
Face repair runs across rows and columns after boundary closure and
pole repair, before recovering parameter trims. A reversal beyond
170 degrees may move an interior point to its neighbor, move a short
return onto the final control point, or reflect a short reversed
departure through the first control point. Each move is bounded
against the controls at the start of the two-pass repair. Positive
rational weights are retained, which makes the same displacement bound
apply to evaluated points.

A cylindrical, conical, or spherical face with two oppositely winding
rims gets a shared meridian when each rim has a unique intersection
with it. Bézier hulls bound the angles reached by other edge and point
bounds and by overlapping pieces of either rim. The reader considers
aligned vertices, intersections from a clear vertex on either rim, and
then the midpoint of the widest clear angle. It partitions shared edges before
assembling any face, preserving the intrinsic curve parameters.
Adjacent spline faces restrict their authored `PCURVE` to the
resulting intervals. The two meridian uses have opposite directions in
the merged loop. Interior loops stay intact. A winding cone or sphere
cap uses the same clearance to avoid angles where its rim turns back.

For a cylindrical or conical band whose rim spans more than one
turn, the reader follows a ruling from each candidate vertex to the
nearest crossing on the opposite rim. Other contacts can block the
ruling before it reaches that crossing. A monotone Bézier piece
adjacent to the crossing can approach within the file tolerance
without blocking it. The reader assembles the resulting boundary on an
unwrapped spline form and plans long-edge cuts on the shared edge table.
A wound boundary already closed by authored edges uses the same form.

Toroidal faces use the winding direction to choose the seam. For rims
that wind about the axis, the seam crosses the tube and the rim
directions select the inside or outside of the torus. For rims that
wind around the tube, as in a quarter elbow, the seam follows a circle
about the axis. End disks share any resulting rim partitions.

For a horn or spindle torus, the boundary determines which signed radial
branch supplies the face. Winding rims start a seam on a clear quarter
line. When the first quarter line crosses a window, the reader tries the
next line and retains the window as a separate trim loop.

For a patch without a winding rim, the reader checks boundary samples
against both meridian branches and revolves the selected circular arc
from pole to pole. This selection uses the geometry with either sign of
the major radius and applies to `DEGENERATE_TOROIDAL_SURFACE` even when
its branch hint differs. All bounds must fit the same branch within the
distance uncertainty. At a pole the UV boundary includes a singular
trim. The poles come from the authored radii in local coordinates so
large translations preserve the distinction between touching and crossing.
Exact collapsed spline control rows place those endpoints on the axis.
Trim evaluation snaps rounding-scale excursions back to a nonperiodic
knot endpoint.

A toroidal support whose absolute major radius exceeds its minor radius
uses the ring-torus form during face assembly, including a negative major
radius or a `DEGENERATE_TOROIDAL_SURFACE` with a branch hint. A negative
major radius maps the authored `(u, v)` to `(u + π, π − v)` in the
positive-radius chart. Face sense and loop traversal account for the
reversed tube parameter. `ReadSurface` retains the authored radius and
flag. Signed ring offsets remain outside the supported assembly cases.

A spline support closed in one direction gets a seam along its
existing knot boundary. The reader clamps an authored unclamped
closed support to its active intervals while retaining its geometry
and parameter units. It uses authored or recovered UV curves to
locate the seam on both rims, preserving the original edge parameters
on any split pieces. This works through `ReadShell`, `ReadSplineShell`,
and `ReadSplineFace`.

When a single spline rim winds toward a collapsed isocurve, the knot
boundary provides the seam from the rim to the pole. The record uses
one spatial seam twice and a singular UV trim across the pole. An
authored point bound within the distance uncertainty becomes the
shared apex vertex. An existing seam is preserved when the loop
already closes in the parameter chart.

On planar faces, projected spline extrema are included in the modeled
domain. Lobes between the boundary sampling stations stay inside the
support used for measuring and meshing the caps.

`ReadSurfaceModel` returns the bodies of a `SHELL_BASED_SURFACE_MODEL`.
A model with one kind of authored shell stays together. A model with
both kinds returns one body per shell, closed shells first and each
group in file order. The exterior of a grouped model references all
its shells. A shell closed by edge incidence has a bounded material
region, even if its input entity is `OPEN_SHELL`.

`ReadSplineFace` and `ReadSplineShell` build B-reps on open and closed
tensor-product B-spline and NURBS supports. The shell reader accepts an
`OPEN_SHELL` ID. It shares vertices and edges by STEP instance ID and
keeps a separate UV trim for each edge occurrence. A bounded `PCURVE`
associated with the face's support is oriented and mapped to the
spatial edge's interval. On open charts, knot-range repair uses the representation
context's distance uncertainty, or 0.0000001 mm when it is absent. The
lift of an authored trim is checked at model-space sample stations
including both sides of interior knots. An occurrence without a
matching authored trim uses the existing fitted-loop recovery.

On a closed spline chart, candidate trims can lift through whole periods.
The reader places the two `SEAM_CURVE` associations by directed endpoint
continuity around the boundary, then aligns the loop by whole periods.
Each occurrence retains the selected spline's degree and weights. A
closed rim uses its edge's vertex as the spline start. An arc whose
interval crosses the original start uses a shifted spline with the same
parameter speed. The reader accepts a closed edge on an open spline
when the vertex occurs at exactly two isolated parameters.

The [two-face STEP fixture](../../tests/Reference/Step/step_spline_shell.stp)
uses one shared edge, distinct chart coordinates, and one reversed
authored trim that overruns a rational support. The [SolidCore probe](../../tests/Reference/SolidCore/src/step_spline_shell.rs)
supplies both authored shared-edge curves through SolidCore's `Trims`
callback, which invokes native assembly and knot repair. The
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineShellTests.cs)
compare directed trim samples, their spatial lifts, sheet area, and welded
mesh area and incidence. They also cover an unchanged raw `PCURVE`,
out-of-tolerance repair, missing authored geometry, and a short mismatched span.

The [explicit seam fixture](../../tests/Reference/Step/step_spline_seam.stp)
writes a rational cylinder side with one linear and one quadratic seam trim.
The [SolidCore probe](../../tests/Reference/SolidCore/src/step_spline_seam.rs)
uses exact curves through the native `Trims` callback and evaluates restarted
edges with the pinned kernel. The [TUnit
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineSeamTests.cs)
compare both seam branches, edge samples, topology, area, and welded mesh
incidence. A second case changes the start of the loop and reverses the
association order. The [pinned cylinder rim
regression](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineReaderTests.cs)
also compares points and derivatives on both halves of each rim using the
pinned SolidCore reference captures.

The [closed cylinder
test](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSolidReaderTests.cs)
reads SolidCore's pinned `closed-spline-cylinder.step` through the
manifold-solid API. It compares record topology, area, volume, and the welded
mesh with [SolidCore](../../tests/Reference/SolidCore/src/step_solid.rs). The
test suite also covers an open plane and NURBS shell, shell-side reversal, an
inconsistent face-use orientation, and refusal of a missing face. They verify
region classification, area, net volume, and mesh orientation, including
reversed shell flags and invalid cavity incidence. The SolidCore comparison
also covers models with only open shells, only closed shells, both kinds, and
a shell whose incidence closes an authored open shell. The [faceted reader
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFacetedReaderTests.cs)
compare the explicit and inferred versions of a tetrahedron, a plane with a
polygonal hole, and invalid polygon loops. Pinned SolidCore reads the same
STEP file.

The [pole
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepPoleReaderTests.cs)
compare full spheres, a hemisphere, and cones with the pinned STEP reader,
including a non-quarter meridian and a rounded apex. The tessellation
comparison uses `BrepTessellationOptions.RefineSurfaceInterior = true` so the
singular chart boundaries can be triangulated and welded. The rounded apex
uses the authored point as the pole at the default 0.001 mm tolerance.
At the explicit 1e-7 mm tolerance the reader creates an exact apex and
retains the authored point in its own vertex loop. Its tolerance covers the
measured projection gap on the analytic cone, as in the pinned Rust reader.

The shared cylinder–dome rim is tested with equatorial, polar, and
oblique sphere axes. The polar cases verify two pole vertices and
three shared edge pieces with opposing uses. The pinned SolidCore
importer rejects the oblique case while recovering an exact pcurve.
Its aligned polar case supplies equivalent topology and mesh values.
SMLib constructs the dome from a cylinder and a clipped sphere with
native Boolean operations. TUnit checks the dome area and volume
against both libraries and the closed-form values.

The sphere-complement fixture shares a circular rim between a cap and the rest
of the sphere. Its variants cross the original longitude wrap, reverse the
face listing, and reverse both face senses. TUnit checks opposite uses of the
rim and the meridian seams. pinned SolidCore supply both face areas. For
reversed faces, SolidCore retains the inward orientation and reports signed
negative volume. The managed solid importer orients the exterior outwards and
verifies the corresponding positive volume.

Ring-torus fixtures cover a single patch, two patches, and a face with both
authored seams displaced from the original chart origin. The tests verify the
seam intersection, both full parameter turns, the shared boundaries, and the
closed welded mesh. SolidCore runs the same STEP entities. Its reference
adapter fits missing UV curves from the analytical torus projection and checks
their three-dimensional lifts on the native form.

The spline-pole tetrahedron verifies a near-collapsed polynomial side and its
rational counterpart. SolidCore reads the same STEP geometry. The reference
adapter supplies rational UV trims by exchanging the endpoint weights of each
linear side. The regression checks the repaired control net and the exact pole
vertex through Record, then compares area, volume, and welded mesh incidence.
The control-line tests also check the displacement bound, vertex choice, and
shared corners.

The near-closed rational cylinder uses a 0.001 mm file uncertainty. TUnit and
SolidCore check its final end lines, seam and welded mesh. The parameterized
control-net tests reproduce the square-tube closure cases and both sides of
the weight-dependent displacement bound, including a net translated by one
million millimeters.

The backtracking block adapts SolidCore's 10 × 20 × 30 mm STEP regression.
Both incident planes use the repaired spline edge. TUnit verifies its
direction and the two lifted trims, then compares the control polygon, area,
volume, and welded mesh with SolidCore. A separate spline sheet compares the
repaired interior row and welded boundary with SolidCore.

The twin-edge box imports 24 declarations as 12 shared edges and compares the
closed solid and welded mesh with SolidCore. Open-shell variants verify
incidence when line forms differ or more than two candidates share their
endpoints. A polynomial and rational spline pair supplies a different authored
UV trim through each declaration of the shared edge. TUnit compares both
lifted trims and reports a bad trim under its original STEP reference.

The folded-wall fixture adapts SolidCore's 10 × 20 × 30 mm box. A variant adds
a point-sized cap and an isolated folded face. Retention cases exercise a
circular end that exceeds the uncertainty and two side curves with different
parameter scales. The retained cylinders preserve both full circle trims,
including when a circle's diameter is within the file uncertainty.

The [inner slit
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFacetedReaderTests.cs)
use a 10 × 10 mm plate with a 4 × 4 mm hole. The fixture includes a two-edge
slit that starts midway along its path and a one-edge slit written as
duplicate declarations. Planar and spline imports match SolidCore's topology,
measures, and welded boundary incidence. A point loop keeps its vertex after
the edges of a slit are discarded, and `TessellateAll` includes it as a
standalone vertex alongside the welded triangles compared with SolidCore. The
retention cases check shared edges, an explicitly marked outer slit, a sole
planar slit, and three separately retraced arms. SolidCore rejects those four
degenerate examples during import. C# preserves the shared, outer, and
branching bounds in portable records and rejects the sole planar slit when no
two-dimensional extent can be recovered.

The [band
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepBandReaderTests.cs)
compare topology, measurements, and welded mesh incidence with pinned
SolidCore. The tube covers aligned and misaligned rims, file order with caps
first, and a neighboring spline cap with an authored rational parameter curve.
The suite covers cylindrical, conical, and spherical sheets, both winding
directions on circular torus bands, and spline bands closed in U or V,
including caps that wind around a pole and a wavy prism with an existing seam.
The windowed spherical band and cone with a backtracking rim verify angular
clearance. The wound cylinder crest tests the first reachable helix crossing
on both sides of a knot. The spindle and horn fixtures verify rims and poles
on one selected branch, including translated poles and a blocked quarter line.
Nonwinding patches compare both radial branches, a negative major radius,
spindle and translated horn poles, and rejection of incompatible bounds.
Signed ring patches on the quarter grid compare directly with SolidCore's
placed revolutions. For the same source away from the grid, SolidCore reports
an exact pcurve limitation. It also reports a degenerate seam on the signed
and hinted half rings. Seam clearance for bands winding around a torus tube or
on a spline support remains open.

## Part 21 output

`StepPart21Writer` in Record writes explicitly supplied `StepRecord` and
`StepParameter` values. Shared geometry reuses identical serialized bodies.
`AddDistinct` assigns independent IDs for topology and products. Complex
components are sorted by keyword and shared across component input orders.
Instance IDs start at one and follow insertion order. Existing references can
point forward to an instance the caller will add later.

`WriteData` returns the instance lines. `WriteFile` adds a minimal header or
writes the metadata supplied in a `StepHeader`. Real formatting uses .NET's
invariant round-trip digits and Part 21 decimal and exponent syntax. Quoted
text uses `\X2\` for BMP characters and `\X4\` for supplementary characters. Tab, LF and CR use individual `\X2\` escapes; other ASCII control characters are omitted.
Nonfinite reals emit `0.` and increment `NonFiniteRealCount`, including repeated
shared additions. Invalid additions leave numbering and diagnostics intact.

TUnit compares the literals, instance IDs and complete sample file directly
with SolidCore's pinned writer. A read-back test checks all header fields and
the double bit patterns of deterministic finite samples. This text writer
supplies the foundation for the geometry, B-rep and product exporters.

## Geometric entity output

A `CurveOnSurfaceRecord` retains the spline support, UV spline, and the
trace's evaluation rectangle and continuation rules. A
`LinearExtrusionSurfaceRecord` retains the profile and displacement per V
unit, including when the profile is a curve on a surface. Both definitions
preserve their parameters through the portable JSON round trip.

STEP writes a curve on a surface as a spatial B-spline, including when it
supplies an extrusion profile. An exact isoparametric cut supplies its
spline directly. Other traces use the spatial Hermite fitter with a default
sampled tolerance of `1e-5` millimeters. The fitter checks corresponding
parameters so the written spline can continue to serve the source trims.

`StepGeometryWriter` in Convert adds geometry to a shared `StepPart21Writer`
in millimeters and radians. Supported curves include lines, finite segments,
circles, ellipses, hyperbolas, parabolas, polylines and splines. It writes
planes, cylinders, cones, spheres, signed and ordinary tori, spline surfaces,
linear extrusions and placed revolutions.
Points, directions and placements can be shared between geometry instances.

A finite segment uses a trimmed line on `[0, 1]`. Open conic entities write
their basis geometry, with edge or trim entities supplying any bounds.
An affine plane uses the STEP orthonormal chart with the same origin and
oriented normal. A ring torus with a nonzero tube phase uses a revolved
circle to preserve its U and V parameters. For spline geometry the writer
compresses expanded knots to distinct knots and multiplicities, preserves
Cartesian controls and positive rational weights, and builds complex
entities for rational curves and surfaces. Clamped curve endpoints and
two-point linear splines determine the curve flags available from the net.

The geometric round trips run against the pinned Rust writer and reader. B-rep
output builds its topology using the same geometry entities.

The writer emits the saved choices, preference and same-sense flag of
an authored curve trim, and both corners and sense flags of a rectangle.
Parameters use the output basis coordinates. In the nested circular
trim fixture, SolidCore retains the outer selectors in file degrees.
The managed reader normalizes those angles, so the writer emits radians
and preserves the traversal on read-back. Offset entities preserve the
authored basis, signed distance and three-state self-intersection flag.
Kernel offsets use `.U.`. A bounded or reversed kernel curve wraps the
completed offset in a trim to keep its offset side. Kernel curve offsets
with a shifted parameter map remain outside this representation.

Surface offsets also compare their positions with the pinned Rust evaluator.
Nested offsets keep the intermediate normal reversal and retain zero and
singular offsets in the exchange definition.

`AddParameterCurve` emits a `PCURVE` with the normalized UV geometry
written in two coordinates. Its definitional representation shares a 2D
parametric context with the other pcurves. `AddCurve` preserves the spatial
curve, preferred representation and association order on surface, seam,
intersection and bounded surface curves. Direct surface associations and
multiple pcurves can share one emitted surface instance. The writer keeps
the original UV curve forms and trim directions, including conics and
rational splines in the output chart units.

`AddParameterCurve(surface, curve)` takes a polynomial or homogeneous UV
B-spline in the caller's surface chart. It transforms the controls through the
writer's chart map before writing them. The knot vector and positive weights
stay on the original curve parameter. TUnit compares the planar UV curve and
its surface lift for a skew plane and a profile-first mirrored revolution.

`AddTransformation` writes a uniform Cartesian operator as an origin,
three orthogonal directions and one positive scale. `AddCurveReplica`
references a parent and its operator. `AddCurve` can also write an imported
replica and any supported nested parent. The three explicit directions
preserve the handedness of mirrored operators. Replica parameters stay
on the parent's grid, including knot sides and trims that cross an angular
seam. Nonuniform scales, shears, singular bases and nonaffine homogeneous
matrices are refused by the uniform operator writer.

`AddSurface(surface, out parameterMap)` maps the source UV chart to
the written chart. An affine plane projects onto its STEP frame.
A placed revolution writes the transformed axis and profile, with the
angle in STEP U and the original profile parameter in STEP V. An
axis-preserving placement may scale along the axis independently of
the scale across it for line, polyline and spline profiles. Circles and
ellipses require a uniform scale. Mirrored placements reverse the angle.
The map includes that reversal and swaps axes when the source puts the
profile parameter in U. Surface offsets reverse their distance when the
map reverses the normal. Standalone authored STEP rectangles and
re-emitted `StepParameterCurve` objects keep the original chart up to
floating-point roundoff.

## B-rep output

`StepBrepExportModel.Create` maps a validated portable B-rep into
material bodies and oriented shells while sharing the source geometry
tables. Each shell records its face uses and each bound records its
directed edge occurrences and source trims. A seam retains both
occurrences of one spatial edge. For a cavity, the shell faces point
out of the cavity volume and its STEP shell use reverses that shell
to orient the material boundary. `StepGeometryWriter.AddExportModel`
writes a prepared model through the same geometry writer as `AddBrep`.

`StepGeometryWriter.AddBrep` validates a complete `BrepRecord` and returns
the IDs of its solids, optional surface model, and primary faces. It writes
one manifold solid per material region, with `BREP_WITH_VOIDS` for regions
with cavity shells. Open shells share a surface model. Shared vertices and
edges keep one identity throughout the output. Each face writes its outer
loop first, followed by inner edge loops and point bounds. The export model
represents both sides of an open sheet face, adding the opposite use when
the portable source has one use. An open shell writes the shared face in
the first use's orientation.

A curve-on-surface edge is written over the modeled edge interval. Its
positive edge tolerance replaces the default fitting tolerance. The
pcurve continues to come from the authored face trim. The pinned Rust
export and TUnit compare the spatial spline's interval and positions for
a nonlinear trim parameterization. TUnit also checks that the emitted
pcurve lifts to those positions.

For a labeled revolution or extrusion, the writer rebuilds the expected
spline and compares its degrees, knots, weights, and controls with the
authored face. The extrusion label retains its generating rectangle and
axis order. The revolution recovers the original angles from the quarter
grid and reads the generator interval from the other axis. When the
forms agree, the inverse spline map converts the 65 trim stations into
STEP profile, angle, and translation coordinates. Transposed charts and
reflected revolution placements update the STEP face sense. A mismatched
form or a placement that cannot be written as a revolution uses the
authored spline and its trims.

Planes and spline faces keep their UV charts through the corresponding STEP
parameter maps. A certified cylinder, cone, sphere, or ring torus uses an
analytic STEP support. The writer checks a supplied label against every
Bézier span of the form by clearing denominators and testing the Bernstein
coefficients of the implicit equation within arithmetic roundoff. Unlabelled
rational forms can propose those supports from their isocurve control
circles, subject to the same whole-form check. A decreasing cone writes
a positive semi-angle about a reversed axis. Tori with an inner radius
within the exchange uncertainty keep the spline chart, as do uncertified
forms and ball patches.

Face flags combine the shell side with the sign of the parameter map or
the normal change when the analytic chart takes over. Closed shells face
out of the material, including cavity walls. An edge with one or two face
uses carries a pcurve for each use with a supported chart. A pair of
pcurves on the same face is emitted as a seam curve. For an elementary
analytic support, the writer samples each authored trim at 65 stations,
lifts those points through the spline face, and projects them into the
written STEP chart. It unwraps the periodic coordinates from the interior
of the face patch so the two uses of a seam keep distinct chart positions.
The samples form a degree-one pcurve on `[0, 64]`. Projection must agree
with the spline face within the exchange distance uncertainty at every
station. If any station fails that check, the spatial edge still carries
the boundary geometry. The sampled pcurve does not bound interpolation
error between stations.

A collapsed UV trim at a pole or apex contributes the common vertex of its
adjacent spatial edges. The writer checks its lift before emitting any
entities. The check bounds the lift with the controls of an extracted
spline patch or isocurve. An inner bound consisting wholly of such trims
becomes a vertex loop. Spline faces keep the spatial edges' pcurves so the
reader can reconstruct the collapsed part of the loop in the same chart.

The writer rejects point and wire shells and a closed shell shared by
two material regions before writing topology.

TUnit compares entity counts, UV lifts, area, and volume with the pinned
SolidCore writer. The closed-shell fixtures compute signed volume from
emitted loops and reverse each bound in isolation to verify the reader's
orientation recovery. The sheet fixtures cover a hole, a point bound, and
a shared edge between polynomial and rational spline supports. The spline
sheet integral uses a relative tolerance of `1e-10` and compares with the
exact area of the two panels. The layout rejection tests compare SolidCore's
refusals and verify an empty STEP exchange after each failure.

Twenty observations from the pinned SolidCore writer cover the four
analytic supports, swapped and reversed charts, and support recognition
with the labels removed. TUnit checks raw face sense, loop connectivity,
trim lifts, and independently computed areas after reading the export.
The pinned `step-export` model supplies the cylinder's wall trim count,
sample count, seam separation, angular span, and height. TUnit also checks
cap pcurves and closed-cylinder volume, an
inconsistent label, an interior control perturbation with unchanged
boundary circles, and the torus clearance fallback.

The singular trim fixtures compare STEP topology, face sense, pcurves,
and area and volume before and after exchange with the pinned writer and
reader. They cover a whole sphere, a cone with an apex, a four-face solid
with a collapsed spline side, and a horn torus sector that retains its spline
chart. TUnit also checks the reconstructed pole locations, independent areas
and volumes, conversion to a vertex loop, and rejection of a false pole
before the writer emits any geometry.

An `ExactRoundSurfaceRecord` retains the construction data of an exact
round alongside the spline form of its face. It stores both supports by
value, the spine class, the section and signed offsets, optional leader and
chamfer data, and the map from the face chart to the leader. The kernel
keeps these fields in an `ExactRoundFaceLabel` and evaluates the face in
the original spline chart. A similarity transforms the support and leader
geometry and scales the lengths. A reflection also reverses each signed
support offset. Swapping the face axes follows the leader map through the
swap. A general nonuniform affine transform retains the transformed spline.

The writer considers an exact round's spline form for analytic output.
The fixed Rust fixture rounds a cylinder rim of radius 10 with a ball
radius of 2.5. TUnit replays the actual face net and its first derivatives,
checks the ring torus radii and sampled trims, and preserves the spline
and pcurves after perturbing an internal control. The complete rounded
cylinder is also exported and read back, with area and volume checked
against SolidCore and closed-form values. Construction and recertification
of an exact round from its definition and the general procedural blend
definitions remain open.

## Faceted geometry output

`StepPartWriter.WriteFaceted` writes named polygonal bodies in an AP242
part. `StepGeometryWriter.AddFacetedBody` adds an individual faceted item
to an existing exchange. Both return the written `FACETED_BREP` and face
IDs. A `StepFacetedBody` supplies indexed polygon shells, with explicit
outer bounds, hole bounds, and bound orientation flags. Build it from a
prepared B-rep with `StepFacetedBody.FromBrep`, or from tessellated
triangles with `BrepMesh.ToStepFacetedBody`. The B-rep path uses edge
endpoints. The mesh path preserves the tessellator's triangle indices.

Each body welds vertices within `1e-6` millimeters using a spatial hash.
Polygon loops share the welded point IDs. Welding removes successive
duplicate vertices, including a repeated first vertex at the end. A loop
must retain at least three distinct vertices. The default requires one
declared closed shell and exactly two uses of each welded undirected edge.
`AllowOpenShells` keeps open and seamed boundaries and combines the input
shells into one faceted item. This mode still emits `CLOSED_SHELL`, the
entity type required by `FACETED_BREP`. The authored polygons determine
the actual incidence.

TUnit compares ten fixed SolidCore cases, including perturbed duplicate
vertices, an unwelded gap, missing faces, split shells, a collapsed loop,
a reversed hole, and both B-rep and mesh inputs. The closed cube cases
also check reconstructed area and volume.

## AP242 part output

`StepPartWriter.Write` wraps named B-reps in one AP242 part. It returns the
Part 21 text, the root representation ID, and the solids, surface model,
and primary face IDs for each input body. An empty body retains its result
position. The file header accepts caller metadata, and the file name supplies
the default product name after removing STEP suffixes. Set `StepHeader.PartNumber`
and `StepHeader.Revision` to author optional product identifiers in the DATA
section. An absent part number writes an empty PRODUCT identifier. A nonempty
one also writes an explicit `part_number` property to distinguish authored
identifiers such as `BODY-1` from generated names.

The writer declares millimeter, radian, and steradian units. The root
context uses the largest body uncertainty. Each body's linked representation
uses the maximum of its supplied uncertainty, its vertex tolerances, and
the `1e-6` mm floor. Equal accuracies reuse a context, and consecutive
bodies with equal accuracy share a representation within their shape kind.
Callers can supply an accumulated body or edge tolerance through
`StepPartBody.DistanceUncertaintyMillimeters`.

Set `StepPartBody.Color` for a body surface color, and `StepPartBody.FaceColors`
for ordered overrides by zero-based record face index. `StepSurfaceColor`
accepts red, green, blue and opacity components from zero to one plus an
optional color name. Opacity one writes the fill style alone. A lower opacity
writes `SURFACE_STYLE_TRANSPARENT` with `1 - opacity` inside the
`SURFACE_STYLE_RENDERING_WITH_PROPERTIES` property list. This is shared by
part and assembly B-rep output. `StepProductStructure` reads the authored
color and opacity from the same presentation structure.

TUnit checks the emitted header, order of linked representations, units,
uncertainty, and face mappings. The sample contains several boxes, a sheet
with a hole, and an empty body. Reopened shapes retain their analytic area
and volume. SolidCore supplies a fresh AP242 export for the same scenario
and the rejection evidence for a part with no faces or nonfinite geometry.

## STEP assembly placements

`StepProductStructure.Read` resolves the graph of definition shapes, assembly
occurrences, plain representation relationships, and mapped items from a
parsed Part 21 exchange. Its tables use the original STEP instance IDs.
`GetInstances` lists definitions in depth-first order with a parent index
for each occurrence, including repeated uses of one definition.

`StepAssemblyOperations.GetPlacedBodies` gives each occurrence of a body a
world transform and the context for reading its geometry in local coordinates.
Occurrence transforms run from child to parent. A mapped item applies the
inverse of its origin, followed by its target and the containing assembly
placement. Each frame origin is read in the unit of its representation.
The same geometry can be read once per body and representation context.

The [shared STEP fixture](../../tests/Reference/Step/step_assembly.stp) covers
repeated and nested products, reversed relationship items, two-dimensional
map origins, signed nonuniform operator scales, and mixed millimeter and
inch contexts. The [TUnit regression](../../tests/TedToolkit.Geometry.Tests/StepTests/StepAssemblyReaderTests.cs)
compares structure and affine coefficients with [pinned SolidCore](../../tests/Reference/step_assembly_placement.solidcore.json).
Cycle detection, singular map origins, depth limits, and instance count
limits have dedicated checks.

`StepGeometryReader.GetUnlistedBodyIds` finds solids, shells, and faces that
stand on their own. Style, layer, and visibility assignments leave their
geometry eligible. `ReadBody` reads a selected topology entity, including
a standalone face as a one-face sheet or the separate bodies of a mixed
surface model. The [unlisted body regression](../../tests/TedToolkit.Geometry.Tests/StepTests/StepUnlistedBodyTests.cs)
compares the eligible IDs and the resulting topology with
[pinned SolidCore](../../tests/Reference/step_unlisted.solidcore.json).

## STEP file body import

`StepGeometryRecordReader.ReadFileTopology()` reads authored body topology
in source ID order. The file record carries its Part 21 header, explicit
representation-context references, assembly count, dangling references, and
per-root topology failures. Within a body, shells retain their file order.
Faces, edges, and vertices are shared by their STEP IDs in first-use order.
Edge and face wrapper orientation is retained separately from the original
curve or surface sense. A loose face is represented by a synthetic open shell.

The file model exposes each readable body's effective units. A body with an
explicit representation uses that context. An unassigned body takes the
file's one distinct usable unit set, including its distance uncertainty.
With zero or multiple distinct sets, unassigned bodies use millimeters and
radians. An unreadable explicit context rejects its body and leaves the
other bodies available.

`ParameterCurves` maps explicit edge IDs to authored curves in association
order, and face IDs to their source surfaces. A shared edge uses the units
of the first body that supplies usable parameter curves. The index preserves
numeric trim endpoints, rational weights, and distinct knot multiplicities.
Conics keep two separately scaled axes so the file can express a conic in
a chart that mixes angles and lengths. The file index represents angle
coordinates and conic parameters in radians. A malformed pcurve has its own
diagnostic and leaves its body and the edge's other readable pcurves available.

Record leaves curve and surface references in STEP ID space and preserves
polygon points before creating any implicit edges. Convert can follow these
references to normalize geometry and build kernel topology. The
[file topology tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFileTopologyTests.cs)
compare the authored graph with [pinned SolidCore](../../tests/Reference/step_file_import.solidcore.json),
including cavities, shared edges, nested orientations, and distinct missing reference pairs.
The [unit and parameter-curve tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFileUnitsAndParameterCurvesTests.cs)
use the same Rust baseline to compare the fallback cases, shared charts,
and per-pcurve failures.

`StepGeometryReader.ReadFileGeometry` resolves that local topology into
vertex positions, directed edge intervals, shared polygon edges and face
supports. It uses the body's effective units and keeps conic parameters
in radians. Line parameters come from projection onto the original line.
Conic intervals follow the combined edge and trim sense. When a spline
edge has distinct vertices, the file mapper uses SolidCore's span-based
sampling and local refinement. Closed spline edges use the original
knot domain in the authored direction. A faceted face derives its plane
from the polygon normal and first side.

The mapped bodies include the original incidence tables. An unsupported
or invalid spatial definition produces a body failure. If no body maps
successfully, Convert attempts the underlying faces as standalone sheets
in each face's representation units or the file's fallback units.
The result retains the failures from the original discovery pass.

The result's `ParameterCurves` index uses only successfully mapped bodies.
A shared edge uses the first successful body's units when it supplies
usable curves. `Source` retains the authored topology and its original
parameter-curve index. The
[mapped geometry tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFileMappedGeometryTests.cs)
compare the vertex coordinates, line and conic intervals, spline projection,
polygon edges and analytic and rational sheet supports with pinned Rust.
The [mapping fallback tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFileGeometryFallbackTests.cs)
compare sheet selection, preserved diagnostics, and the shared-edge index
after a geometry failure.

`StepGeometryReader.ReadSolids` reads the local bodies of every solid or
shell-based surface model in the exchange. The decoder uses representation
contexts, attaches product names through the shape assignments, and returns
the source face ID for each record face. Mixed surface models contribute
their closed shells first and then their open shells. When a mixed model has
one open shell, that body carries the model's original ID and name.

Each failed item has an ID and a diagnostic. Other items remain available,
including readable shells from a failed mixed model. The reader starts with
the context's distance uncertainty. When a shorter nonzero edge calls for
finer precision, it tries again at a quarter of that edge length, subject
to the tolerance floor, and reports the result.

The [STEP file import regression](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFileImportTests.cs)
compares all output bodies and failures, names, face IDs, dimensions, and
the short-edge retry with [pinned SolidCore](../../tests/Reference/step_file_import.solidcore.json).

`StepImportedBody.FindTopologyIssues()` checks the mapped shell faces,
face bounds, and edge endpoints. An issue identifies the owning table
index, the missing target, and the original STEP face ID when available.
This can validate a locally edited import before passing its record to
the kernel. `BrepRecord.ValidateTopology()` additionally checks loop
closure and shell and region incidence. The
[mapped body comparison](../../tests/Reference/step_mapped_topology.solidcore.json)
includes a standalone faceted sheet, vertex loops, and multiple broken
links in a single body.

### Geometric validation properties

After importing local bodies, compare their measurements with the geometry
figures written by the source application.

```csharp
var exchange = StepPart21.Parse(text);
var imported = StepGeometryReader.ReadSolids(exchange);
var structure = StepProductStructure.Read(exchange);
var issues = StepGeometryReader.CheckGeometricValidation(structure, imported);
```

`StepGeometricValidation.ReadStated(exchange)` reads the source figures in
millimeters, square millimeters and cubic millimeters. The comparison uses
each part's local geometry and reports differences, missing bodies, geometry
that cannot be measured, and solids that imported as open sheets. Area and
volume use a relative allowance of 0.001. A center uses the same fraction
of the part's characteristic size. Assembly totals are omitted.

## STEP body and face recovery

`ReadBodyExcludingFaces` accepts either the underlying face ID or the
oriented face occurrence ID. Remaining faces share their edges within the
recovered body. Free boundaries are allowed, and a closed cavity retains
its void region. The reader refuses a selection that empties a shell.

`ReadBodyAsSheets` allows free boundaries while keeping all supplied
faces. `ReadBodyFaces` reads each face independently in shell order and
reports a failure against the authored face occurrence. A successful face
retains its source ID and shell orientation.

The [STEP recovery tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepRecoveryTests.cs)
check the retained topology, rejected cases, and isolated faces against
[pinned SolidCore](../../tests/Reference/step_recovery.solidcore.json).

## AP242 assembly output

`StepAssemblyWriter.Write` takes a product table and root index. Each
reachable definition is emitted once in input order. The result keeps
the original product indices and reports the shape representation and
body output for each reachable product. An occurrence uses a
child-to-parent `Transform3d` and has its own placement entity, even
when another occurrence uses the same coordinates. Set `StepAssemblyProduct.PartNumber`
and `StepAssemblyProduct.Revision` per definition; their defaults are empty.

The product structure reader resolves the identifiers on `StepProductDefinition`,
and the geometry reader exposes them on `StepImportedBody`. The importer first
considers the PRODUCT identifier, then explicit part/drawing number properties,
and resolves revision from its explicit property or formation identifier. Numeric
identifiers and authored generated-looking names are accepted; placeholders,
oversized values and unsupported control characters are ignored. The STEP file
HEADER retains its own metadata independently of the DATA product identifiers.

The writer links occurrence definitions and their parent and child
representations through `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`.
Names default to the child product name and the one-based occurrence
position. The STEP placement must be a finite, right-handed rotation and
translation. Matrix coefficients, axis lengths, and axis orthogonality
use the pinned SolidCore rigidity checks.

The graph walk caches each visited product's subtree height. A product
reused lower in the hierarchy is checked at its new depth, and each
reachable path can contain up to 65 products. Cycles, invalid child
references, and roots with no reachable faces are refused.

The assembly fixture compares product and body counts, relationship
directions, occurrence names, and frames with the pinned Rust writer.
TUnit independently composes placements for three occurrences of the
same box and checks the resulting world positions. A shared 65-level
chain emits 128 occurrences and one copy of the box geometry. The
refusal tests cover the deeper shared path, a cycle, and nonrigid and
nonfinite matrices.

| Pinned SolidCore source and regression | Managed evidence |
| --- | --- |
| `solidcore-record/src/step/p21.rs::parses_simple_and_complex`, `short_entity_names_read_as_their_long_names` | Exact parameter variants, short entity names, header fields, quoted and binary values, multiple DATA sections, and deterministic instance order. |
| `solidcore-step/src/write.rs::{Writer,real,string}`, `geom_tests.rs::string_writes_characters_outside_the_bmp_as_x4`, and `write/product.rs::numbers_and_strings` | Deterministic Part 21 text, distinct and shared instance IDs, stable complex components, Unicode and punctuation, nested real diagnostics, all header fields, and finite double round trips. |
| `solidcore-step/src/write.rs::GeomWriter` and `write/topology.rs::{knots_of,known_flags,plane}` | Analytic curves and surfaces, spline nets, polylines, signed tori and named sweep entities. TUnit checks geometry after a STEP round trip, shared placements, explicit knots and weights, surface breaks, the ring torus phase and spline flags. |
| `solidcore-step/src/write.rs` trim and offset branches and `geom_tests.rs::{polyline_and_trimmed_curve,offset_and_trimmed_surfaces,offset_curve_reads_and_round_trips}` | TUnit verifies nested and directed trims, parameter and point selections in output units, rectangular basis sharing, signed offsets and their flags. Pinned Rust verifies the exchanged definitions and supported evaluations. |
| `solidcore-step/src/write.rs::GeomWriter` surface-curve and pcurve output and `geom_tests.rs::{surface_curve_with_pcurves_shares_its_surface,pcurves_scale_with_the_surface_parameters}` | TUnit verifies two-coordinate curve entities, the shared parametric context, seam lifts, mixed UV units, rational and reversed curves, and association order. SolidCore's writer and reader supply geometric and metadata comparisons. |
| `solidcore-step/src/write.rs::GeomWriter` replica output and `geom_tests.rs::curve_replica_round_trips` | TUnit verifies uniform scale, rotations, reflections, nesting, parent and operator sharing, and angular trims in the output units. SolidCore's writer and reader supply transformation and curve samples. |
| `solidcore-step/src/write/topology.rs::{placed_curve,revolution,Map}` | TUnit checks output UV maps, points, derivatives, angular periodicity, profile domains, rational weights, signed offsets and invalid placements. The pinned SolidCore topology adapter and STEP round trip supply the reference charts and points. The signed-volume regression in `write_signed_volume.rs` also needs B-rep export. |
| `solidcore-step/src/write/topology.rs::pcurve` | TUnit checks polynomial and rational UV control mapping, preserved knots and positive weights, shared support, and lifted points and tangents. SolidCore writes and reads the mapped trims. SMLib evaluates the equivalent trims and lifts. |
| The three damaged-header regressions in `p21.rs` | Header recovery, a missing header terminator before both DATA forms, and correct line numbers after 100,000 malformed header records. |
| `hostile_text_is_an_error`, `run_terminators_are_searched_once` | Malformed numbers and delimiters, depth checks, real overflow, duplicate IDs, BOM and Unicode escapes, and 100,000 repeated escaped or unterminated runs. |
| The four resource-limit regressions in `p21.rs` | UTF-8 byte length, count budgets for nested values and component records, and duplicate IDs counted as instances. A supplementary character crosses a UTF-8 counting chunk boundary. |
| `solidcore-step/src/units.rs`, `geom_tests.rs::{placement_axes_are_made_orthonormal,units_scale_lengths_and_angles}` | SI prefixes, inch and degree conversion, referenced uncertainty, fallback units, a cyclic conversion, and placed geometry with independent analytic values. |
| The line, conic, and analytic surface cases in `solidcore-step/src/geom_tests.rs` | Analytic points and first derivatives, geometry-error cases for the supported entities, and JSON surface and frame record round trips. STEP writer round trips remain open. |
| `solidcore-step/src/assembly.rs::onto_knots` | Each shared edge occurrence is checked on its own open spline support before it enters the record. |
| `solidcore-step/src/topology.rs::{open_or_closed,loop_on_open_curve}` and `solidcore/src/eval/pcurve.rs::restart_curve` | Full turns with a new start, directed arcs across the seam, and loops with two distinct passes through their vertex. |
| `solidcore-step/src/topology_tests.rs::{a_cylinder_has_a_seam_used_twice_by_its_side,closed_spline_seam_mapping_preserves_sense_and_geometry}` | Both uses of one edge on a closed spline face, distinct authored UV spline degrees, stable loop placement, and welded cylinder mesh area and incidence. |
| `solidcore-step/src/topology_tests.rs::a_cylinder_with_edges_across_closed_spline_seams_is_solid` | A four-face manifold solid with two planar caps and two analytic sides. The restarted spline rims are shared by caps and sides. |
| `solidcore-step/src/topology_tests.rs::a_solid_with_a_void` and signed shell flux in `solidcore-step/src/assembly.rs` | An external shell and independently oriented cavities form distinct regions. Reversing the authored outer shell still yields positive net material volume. |
| `solidcore-step/src/topology.rs::{items,model_shells,item_shells}` | Surface-model body grouping, topology, area, and volume compare with the pinned STEP reader. |
| `solidcore-step/src/topology.rs::{poly_loop,point_vertex,loop_plane}` and `solidcore-step/src/topology_tests.rs::a_faceted_brep_of_poly_loops_is_a_closed_solid` | Shared polygon edges, inferred planes, outer and inner planar bounds, welded tessellation, and rejection of invalid polygons. |
| `solidcore-step/src/assembly.rs::whole_sphere`, `assembly/seams.rs::pole_seam`, and the corresponding vertex-loop regressions in `topology_tests.rs` | One and two stated sphere poles, cap closure at a declared pole, point-loop retention, and strict versus authored distance uncertainty. |
| `solidcore-step/src/assembly/seams.rs::{split_at_poles,through_at}` and `topology_tests.rs::{a_ball_bounded_by_its_seam_alone,a_dome_whose_rim_runs_through_both_poles_of_its_sphere}` | Both curve senses of an authored sphere seam and both dome-axis orientations. The oblique dome exercises refinement between sample stations and is compared against equivalent native geometry. |
| Spherical branch of `solidcore-step/src/assembly/seams.rs::{complete_slits,closed_at_poles,seated,on_meridian,meridian_slit}` | TUnit compares a rotated two-edge boundary and a reseated sphere with the pinned STEP reader. The authored edges keep their intervals and endpoints, both poles close with singular trims, and the analytic area and volume agree with SMLib. A small-circle slit is refused. |
| Two-pole revolution and U-closed spline branches of `solidcore-step/src/assembly/seams.rs::{complete_slits,spline_axis,closed_at_poles,on_meridian,meridian_slit}` | A double cone imports with both exact pole trims and the original edge beneath its equator. The placed revolution chooses a meridian a quarter turn from its profile. The rational spline follows its original U knot seam. Rejection cases exercise a nonmeridional circle on the revolution and a meridian off the spline's knot seam. |
| `solidcore-step/src/assembly/seams.rs::{restarted,start_splines_clear_of_faces}` | The new U domains compare with SolidCore for a patch across zero, an off-start authored seam, and a patch touching zero. TUnit checks positions and first partials around the full support, authored trim degree, bounded trim coordinates, Record round trips and welded meshes. |
| `solidcore-step/src/assembly/seams.rs::{complete_sphere_outside,patch_beside}` | A shared cap and its complement close the sphere. STEP orientation and longitude-wrap variants compare both areas, Record topology, body volume, and welded mesh with pinned SolidCore. |
| `solidcore-step/src/assembly/seams.rs::{complete_outsides,seat_torus_seams,widest_free}` | A ring torus with one or two patches and a torus with authored seams compare seam placement, patch incidence, total measures and mesh topology. Patch areas also follow the analytical torus formula. |
| Ring-torus branch of `solidcore-step/src/assembly/seams.rs::{complete_slits,torus_slit}` | TUnit compares partial slits in both directions of the chart and a closed circular slit. Supported slits retain their authored edge geometry, close the full torus, and agree with SolidCore's topology and welded mesh. Both importers reject a chord that lies off the seam circles. |
| `solidcore-step/src/assembly/frames.rs::turn_about_axes` and `solidcore/src/eval/form.rs::edge_on` | A closed cylinder split into two coaxial faces uses an authored meridian 45 degrees off the original frames. Both faces and the shared circle adopt one grid. TUnit compares the frames with SolidCore, checks linear lifts on both occurrences and a Record round trip, and verifies the welded shell and measures against pinned SolidCore. |
| `solidcore-step/src/assembly.rs::{loop_area,face_pcurves}` | TUnit compares the signed UV areas and face side of planar and spline plates with a same-direction hole, a hole marked as outer, or a clockwise outer bound. A closed cylindrical solid with an inconsistent cap also matches SolidCore's mesh incidence and body measures. |
| `solidcore-step/src/assembly/touching.rs::join` and the two touching-hole regressions in `topology_tests.rs` | TUnit covers the graph walk and ambiguous contacts, a leaning prism whose tangent bore joins its top outer loop, and a sheet with two contacts that keeps both bounds. SolidCore supplies the same STEP topology and welded meshes. |
| `solidcore-step/src/topology.rs::poles_within` and the near-collapsed spline side and tetrahedron regressions in `topology_tests.rs` | The spline control line is repaired before UV recovery. TUnit checks the resulting pole, rational weights, exact neighboring sides, the displacement bound, Record round trips, and welded mesh incidence. |
| `solidcore-step/src/topology.rs::closed_within` and the near-closure, unclamped-end and rational-weight regressions in `topology_tests.rs` | TUnit tests a seam-repaired rational cylinder through standard STEP entry points and checks the displacement bound on translated control nets. |
| `solidcore-step/src/topology.rs::{unfold_line,unfolded_curve,unfolded_surface}` and the control-polygon regressions in `topology_tests.rs` | TUnit tests interior reversals, short runs at either end, both directions of a surface net, and combined movement at shared controls. Native STEP comparisons cover a shared block edge and a repaired spline support. |
| `solidcore-step/src/assembly.rs::merge_twin_edges` and `topology_tests.rs::edges_written_twice_on_one_curve_record_are_one_edge` and `edges_written_twice_on_different_curve_records_are_not_merged` | TUnit verifies exact pairs, different line forms, ambiguous three-edge groups, and authored trims retained on both spline-face occurrences. |
| `solidcore-step/src/topology.rs::{bound,meet,edge_between,join_vertices}` and the closed-edge vertex regressions in `topology_tests.rs` | TUnit compares cylinder rims and a closed spline with repeated endpoint declarations, overlapping-tolerance corner joins, and a protected short edge declared elsewhere in the file. Reversing the bound or face flag preserves the joined corner's position, incident edges, and tolerance. TUnit also verifies rejection of a zero-length line and retention of a sub-tolerance circular arc. |
| `solidcore-step/src/topology.rs::{edge,map_edge,conic}` and `assembly.rs::raise_vertex` | TUnit compares a repaired skew line, projected boundaries with measured vertex reach, and an accepted and refused circular endpoint. The 0.2 mm endpoint-gap plate is meshed with the same 0.025 mm chord setting in both implementations. |
| `solidcore-step/src/topology_tests.rs::parabola_and_hyperbola_edges_bound_faces` | TUnit compares both types of conic sheet, spatial edge samples, the face trims and Record conversion, and valid welded meshes. |
| Polyline branch of `solidcore-step/src/topology.rs::{map_edge,open_or_closed}` and `topology_tests.rs::closed_spline_seam_mapping_preserves_sense_and_geometry` | TUnit compares both senses of a short edge across the original seam, a full ring at its original and relocated seams, a closed interval on an open chain, and a tolerant open edge with a sense mismatch. A proper replica preserves segment parameters. Shared STEP cases check intervals, points, topology, mesh, and refusal of repeated points or excessive reach. |
| `solidcore-step/src/topology.rs::circle_edge` and `topology_tests.rs::{a_cylinder_with_edges_across_closed_spline_seams_is_solid,a_closed_edge_on_a_spline_that_runs_on_past_a_full_turn_is_the_turn_between_its_passes}` | TUnit verifies the circle labels on the qualifying rims of the pinned cylinder, an exact rational quarter arc with a shifted knot range, and a full circle. It checks a contradictory sense, a five-quarter spline with one identifiable turn, and refusal of absent or ambiguous turns. The C# importer retains the authored UV curve and its sample agreement on an associated spline edge. |
| `solidcore-step/src/assembly.rs::drop_hairpin_faces` and `assembly_tests.rs::a_wall_no_wider_than_the_tolerance_is_left_out` | TUnit verifies folded wall removal, point-sized caps, vertex and edge compaction, restored manifold closure, and both retention guards. The retained cylinders exercise complete UV winding at small scales. |
| `solidcore-step/src/assembly/seams.rs::{drop_inner_slits,slit_path}` | TUnit verifies duplicate pairing, cyclic detection, global edge incidence, retention of explicit and point bounds, and welded planar and spline plates. |
| `solidcore-step/src/assembly/seams.rs::{band_seam,join_by_seam,split_edge}` and `topology_tests.rs::bands_and_caps_without_seams_get_one` | Both side meridians of a tube, rim splits carried to neighboring faces, and a hemisphere with an inferred pole. |
| `solidcore-step/src/topology_tests.rs::a_quarter_elbow_gets_a_seam_round_the_axis` | A capped quarter elbow with aligned and displaced rim starts, and open inner and outer torus bands. The same STEP entities run through SolidCore and TUnit for topology, measurements, and mesh incidence. |
| `solidcore-step/src/topology_tests.rs::a_spline_closed_in_v_without_a_seam_gets_one` and the `Kind::Iso` branch of `assembly/seams.rs::band_seam` | The unclamped cubic prism is clamped at its original active knots, and the U-closed rational cylinder retains its authored parameter curve after an interior cut. Both are compared with pinned SolidCore for topology, area, volume, and mesh. |
| `solidcore-step/src/topology_tests.rs::a_spline_cone_closed_in_v_gets_a_seam_to_its_apex` and the `Kind::Iso` branch of `assembly/seams.rs::pole_seam` | The cubic cone gains an inferred or authored apex and a doubled seam with a singular trim. A U-closed rational cone splits its rim at the seam and shares both pieces with its planar cap. The SolidCore comparison covers topology, area, volume and mesh. |
| `solidcore-step/src/topology_tests.rs::a_wavy_spline_prism_with_its_seam_gets_no_other` | The 30-wave quintic prism retains the same three edges and two UV branches of the authored seam. Planar caps include the rim extrema. |
| `solidcore-step/src/assembly/seams.rs::{blocked_angles,once_start}` and `topology_tests.rs::{a_band_whose_vertices_line_up_across_a_hole_gets_its_seam_clear_of_it,a_cone_to_its_tip_whose_edge_turns_back_gets_its_seam_where_the_edge_passes_once}` | A spherical band splits both rims away from the intact window. A cone puts the seam through a single-pass part of its rim. The Rust replay checks seam endpoints, topology, area and mesh incidence. SMLib's analytic surface derivatives independently give the areas of the retained regions. |
| `solidcore-step/src/assembly/seams.rs::{wound_band_seam,meets}` and `topology_tests.rs::a_seam_that_ends_beside_a_joint_of_a_helixs_pieces_is_not_taken_to_meet_the_next_piece` | Both near-knot offsets preserve the ruling from the circle to the lower helix. Two adjacent two-turn strips retain their shared authored edge. TUnit compares topology, seam height, area and welded mesh incidence with SolidCore. |
| `solidcore-step/src/topology/swept.rs::{torus_revolved,conic_side_arc}` and the torus regressions in `topology_tests.rs` | The capped half torus and spindle bands, the near-quarter short edge, the negative radial branch, and a window blocking the first quarter line. All six horn placements and all three near-horn placements retain an exact collapsed profile end. Nonwinding patches verify signed branches, poles and incompatible bounds. SolidCore supplies topology, area, volume and mesh evidence. |
| Ring cases of `solidcore-step/src/topology/swept.rs::torus_revolved` | Signed and hinted ring patches preserve positions, first partials under the chart map, trim sense and Record round trips. Signed and hinted half rings share the seam rims with their annulus and close as manifold solids. TUnit compares the direct quarter-grid imports and the equivalent regular rings with pinned SolidCore. |
| `solidcore-step/src/topology/swept.rs::{spline_circle,canonical,offset}` | The [cylinder](../../tests/Reference/Step/step_faceted.stp), [torus](../../tests/Reference/Step/step_toroidal_seams.stp), and [polar](../../tests/Reference/Step/step_poles.stp) fixtures cover either sweep direction, an exact rational circle, planar and curved offsets, and refusal of collapsing supports. SolidCore supplies the analytic parameters, topology and welded mesh observations. |

The managed reader takes `StepParseOptions`, `CancellationToken`, and
`IProgress<StepReadProgress>`. Callers can tighten individual resource
budgets. Progress counts UTF-16 code units of the supplied text, and the
text budget counts UTF-8 bytes. The nominal 64-component bound is enforced
before a 65th record is read. A malformed header can be skipped, with
resource limits applied across the whole exchange. Edition-three
ANCHOR, REFERENCE, and SIGNATURE sections are skipped with quoted values,
resource identifiers and comments recognized so a literal closing
keyword does not terminate the section early.

The [SolidCore probe](../../tests/Reference/SolidCraftCore/src/step_exchange.rs)
and [managed geometry
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepGeometryReaderTests.cs)
read the same [STEP fixture](../../tests/Reference/Step/step_analytic.stp).
The [parser
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepExchangeTests.cs)
use the [current Rust exchange snapshot](../../tests/Reference/step_exchange.solidcore.json)
for syntax comparisons, including the pinned closed-spline cylinder and
assembly exchange files. Both files have the same Git blobs at the historical
and current pins. All 67 observations, including counts, units, samples, and
refusals, matched the historical capture in the current-pin Rust replay.

```sh
dotnet run --project build/Geometry.Reference -c Release -- current --fixture step-exchange --output .reference/step_exchange.solidcore.json
TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE="$PWD/.reference/step_exchange.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/Step*Tests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-spline-shell --output .reference/step_spline_shell.solidcore.json
TEDTOOLKIT_SOLIDCORE_STEP_SPLINE_SHELL_REFERENCE="$PWD/.reference/step_spline_shell.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepSplineShellTests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-spline-seam --output .reference/step_spline_seam.solidcore.json
TEDTOOLKIT_SOLIDCORE_STEP_SPLINE_SEAM_REFERENCE="$PWD/.reference/step_spline_seam.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepSpline*Tests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-solid --output .reference/step_solid.solidcore.json
TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE="$PWD/.reference/step_solid.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepSolidReaderTests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-voids --output .reference/step_voids.solidcore.json
TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE="$PWD/.reference/step_voids.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepVoidReaderTests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-faceted --output .reference/step_faceted.solidcore.json
TEDTOOLKIT_STEP_FACETED_SOLIDCORE_REFERENCE="$PWD/.reference/step_faceted.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepFacetedReaderTests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-poles --output .reference/step_poles.solidcore.json
TEDTOOLKIT_STEP_POLES_SOLIDCORE_REFERENCE="$PWD/.reference/step_poles.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepPoleReaderTests/*'
```

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-bands --output .reference/step_bands.solidcore.json
TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE="$PWD/.reference/step_bands.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepBandReaderTests/*'
```
