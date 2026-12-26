# SolidCraft Sketch port

The last verified Sketch baseline is `13a6beea21ffc0b256c746c4d794a2e9fa572c89`.
The [active SolidCraft pin](../../solidcore-pin.json) is newer. The
[migration inventory](../porting/solidcore-0c742e1.md#solidcraft-geometry-outside-the-mirror)
tracks the pending cumulative Sketch update. This port follows
`crates/sketch` for constraint geometry, solving, and solver diagnostics.
Sketch exposes headless constraint data, measurements and solving behavior.
The constraint tests submit numeric parameter changes and temporary point
positions directly to the solver, then check which constraints hold and
whether a failed solve preserves the prior model. Host applications own
pointer input, dragging, selection, snapping, editor controls and rendering.
Sketch depends on public Geometry APIs and has its own tests and reference
fixtures. The [main solution](../../TedToolkit.Geometry.slnx) builds both
suites. Build the [Sketch test project](../../tests/TedToolkit.Geometry.Sketch.Tests/TedToolkit.Geometry.Sketch.Tests.csproj)
for focused solver development.

## Spatial wire contacts

The current SolidCraft checkout supplies the cases in
[`wire_solve_tests.rs`](../../externals/solidcraft/crates/sketch/src/wire_solve_tests.rs#L1513).
The historical baseline below still applies to the other workstreams.

| Constraint | Managed entry and source comparison |
| --- | --- |
| Perpendicular and plane tangent | `SketchConstraintSolver.SolveWires` binds a segment, an arc tip or a control spline leg to an explicit plane or a reference slot. [Plane contacts](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/WirePlaneContactTests.cs) checks the initially flat line, endpoints of the vertical arc and both control legs. See `wire_solve.rs:644–665` and `cad-geom/src/constraint.rs::perpendicular_to_plane`, `line_tangent_to_plane`, `direction_tangent_to_plane` and `arc_end_tangent_to_plane`. |
| Curve tangent | `SketchConstraintSolver.WireCurveTangencies.cs` evaluates the supporting line or circle of a fixed reference or moving target. [Curve contacts](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/WireCurveContactTests.cs) reproduces the planar circle, line and 3D control curve fixture at `wire_solve_tests.rs:1554`. The direction equations use the leg or chord length in the automatic derivative calculation. The selected segment-end plane case uses the distance at the near point and the weighted leg direction. |

Call `SketchConstraintSolver.ResolveWireTangent` when authoring a relation.
It records the selected end before the solver moves any points.
[Selection tests](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/WireContactSelectionTests.cs)
check explicit ends, a tie at equal distance, joined segments and arcs, and
refusal of conflicting picks. See `wire_solve.rs::tangent_relation`,
`tangent_kind` and `tangent_to_plane`.

The Release runs passed 267/267, 275/275 and 281/281. The point addresses
belong to the request. Resolve component placement and update fixed references
before solving. Trim persistence and corner
reassignment still require verification.

## Historical progress at 13a6beea2

All nine workstreams have managed Release verification, native comparisons,
and recorded differences. Sketch takes resolved geometry and request
addresses. The host owns document identity, persistence, and UI.
The focused Release build completed with zero warnings and all 260 managed
tests passed. The pinned SolidCraft Sketch library suite passed 708 tests
with 3 ignored.
The 32 reference files contain 364 captured observations.

| Item | Scope | State | Remaining work | SolidCraft source |
| --- | --- | --- | --- | --- |
| 01 | Fixed planar points, coincidence, horizontal and vertical alignment, and remaining freedom | Verified in [Batch 01](#batch-01) | | `model.rs`, `solver.rs`, `union_find.rs` |
| 02 | Coupled solve, local Jacobians, rank, cancellation, and conflict attribution | Verified. [Arc equations](#batch-03c), [shared-center lifts](#batch-02c), [independent components](#batch-02d), [failure diagnostics](#batch-02e), [exact conflicts](#batch-02f), [large sparse components](#batch-02g), and [near-singular recovery](#batch-02h). | | `solver.rs`, `linalg.rs`, `sparse.rs`, `cancel.rs` |
| 03 | Planar segments, circles and arcs bound to points, driving and reference dimensions | Verified. Point distances, [segment lengths](#batch-03a), [circle dimensions](#batch-03b), [arc dimensions](#batch-03c), [segment angles](#batch-03d), [point-to-line](#batch-04a), [point-to-round](#batch-04b), [curve gaps and slot length](#batch-04c), [fixed-anchor recovery and edits](#batch-03e), and [indirect and curve-pair anchors](#batch-03f). | | `model.rs`, `solver.rs`, `tests.rs`, `loci.rs` |
| 04 | Parallel, perpendicular, collinear, equal, concentric, midpoint, symmetry, and tangent relations | Verified. [Segment relations](#batch-03d), [point midpoint and symmetry](#batch-04a), [straight and round tangency, equal radii and concentricity](#batch-04c), [line symmetry and short reference axes](#batch-04d), [designated free-form tangency](#batch-04e), [automatic tangency](#batch-04f), and [equal ellipse semiaxes](#batch-05b). | | `solver.rs`, `construct.rs` |
| 05 | Point-on-curve, curvature, and authored branch selection | Verified. Point-on-curve and point-along for [segments and arcs](#batch-04a), [circles](#batch-04b), [rational quadratic conics](#batch-05a), [ellipses](#batch-05b), [control splines](#batch-05c), and [fit splines](#batch-05d). [Shared-endpoint curvature](#batch-04e) and [authored branches through direct and indirect anchors](#batch-05e). | | `curves.rs`, `nurbs.rs`, `loci.rs` |
| 06 | Redundancy, determined entities, disconnected components, and failed edits | Verified. [Disconnected solving and whole-request rollback](#batch-02d), [determined geometry](#batch-06a), [redundant constraints](#batch-06b), [constraint inspection](#batch-06c), [dimension-transaction rollback](#batch-07a), and [failed point targets](#batch-07b). | | `redundancy.rs`, `linalg.rs`, `decompose.rs` |
| 07 | Re-solving after parameter and point-position changes | Verified. [Dimension transactions and continuation](#batch-07a), [point-position targets and least motion](#batch-07b), [branch checks and a 24-length edit](#batch-07c), and [bounded long-linkage edits](#batch-02g). | | `solver.rs`, `continuation_tests.rs`, `least_motion_tests.rs`, `cursor.rs` |
| 08 | Linked geometry, patterns, and offsets | Verified. [Planar link refresh](#batch-08a), [pattern constraints](#batch-08b), [analytic pattern instances](#batch-08c), [single-curve offsets](#batch-08d), [joined analytic offsets](#batch-08e), [convex offset topology](#batch-08f), [free-form pattern instances](#batch-08g), [analytic offset continuation](#batch-08h), [projected link rebuild](#batch-08i), [certified offsets of individual free-form curves and their derived splines](#batch-08j), [unnamed nested face boundaries](#batch-08k), and [trimmed and mixed free-form offset chains](#batch-08l). | | `link.rs`, `link_rebuild.rs`, `link_loops.rs`, `pattern.rs`, `offset.rs`, `offset_topology.rs`, `freeform_offset.rs`, `freeform_offset/trim.rs` |
| 09 | Spatial wires, dimensions, axes, plane references, and conflict reports | Verified. [Straight-wire solving and diagnostics](#batch-09a), [moving circular arcs](#batch-09b), [fixed references and model planes](#batch-09c), and [temporary targets and spline rebuilds](#batch-09d). | | `wire.rs`, `wire_solve.rs`, `wire_solve_tests.rs`, `catmull_rom.rs` |

## Geometry prerequisites

The planar point batches use the public [`Point2d`](../../src/TedToolkit.Geometry/Point2d.cs)
type and can advance alongside the Core port. For each batch, match its
geometric operations to public Geometry entry points and their recorded
evidence. Hold a batch when one of its required operations is missing or
unverified. The Geometry port owns those prerequisites.

The spatial wire solver calls derivative-aware plane and curve residuals
and circle constructions. SolidCraft exposes them through
[`services::constraint`](../../externals/solidcraft/crates/kernel/src/services.rs).
The implementation lives in SolidCraft's vendored SolidCore under
[`eval/constraint.rs`](../../externals/solidcraft/solidcore/crates/solidcore/src/eval/constraint.rs)
and [`solidcore-ops/src/constraint.rs`](../../externals/solidcraft/solidcore/crates/solidcore-ops/src/constraint.rs).
Core has verified the [spatial residuals, Jacobians and constructions](../porting/solidcore.md)
at the SolidCraft pin. Batch 09 can use the public
[`ConstraintGeometry3d`](../../src/TedToolkit.Geometry/ConstraintGeometry3d.cs)
and [`ConstraintOperations`](../../src/TedToolkit.Geometry.Ops/ConstraintOperations.cs)
entry points. The wire model, operand binding, solve loop and reporting
belong to Sketch.

## Batch 01

The [planar point solver](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.cs)
adapts the coordinate residuals in `solver.rs` and the disjoint sets in
`union_find.rs`. The equations in this batch are coordinate equalities
and can be solved directly. Each unanchored coordinate group takes its
mean to minimize squared displacement. Each such group contributes one
degree of freedom. Fixed coordinates remain at their authored values.
Two unequal fixed coordinates in one group cause a conflict. This exact
conflict rule is stricter than the native iterative solver near its
residual tolerance.

The [managed regression tests](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/SolveTests.cs)
adapt the horizontal-motion case in `under_constrained_reports_dof` and
the fixed and free coincidence cases in `zero_distance_matches_coincident`.
They cover vertical alignment, transitive anchors, repeated relations,
invalid input and atomic conflict refusal. The public API takes points
and point-index relations in one request. The native sketch's persistent
IDs, implicit origin, curve editing, nonlinear constraints and redundancy
diagnostics belong to later items.

The pinned Rust tests `under_constrained_reports_dof` and
`zero_distance_matches_coincident` pass with Rust 1.99.1. The
[native observations](../../tests/Reference/Sketch/point_constraints.solidcraft.json)
record six cases with status, remaining freedoms and solved coordinates.
The Release TUnit suite passes all eight tests, including the differential
test with a coordinate tolerance of `1e-7` sketch units. On conflict, both
solvers retain all input positions in the recorded case.

Regenerate the observations with the pinned Rust toolchain and a native
linker. On Windows, use a Visual Studio developer PowerShell.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --output tests/Reference/Sketch/point_constraints.solidcraft.json
```

Build and run the Sketch tests from the Geometry root with separate artifacts.

```powershell
dotnet build tests/TedToolkit.Geometry.Sketch.Tests -c Release --artifacts-path .reference/sketch-dotnet
dotnet run --project tests/TedToolkit.Geometry.Sketch.Tests -c Release --no-build --artifacts-path .reference/sketch-dotnet
```

## Batch 02a

The [point-distance solve](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Distance.cs)
uses the existing planar coordinate groups and evaluates the Euclidean
distance residual from `solver.rs`. Distances up to `1e-9` sketch units
reduce to coincidence. Positive distances contribute a row with analytic
point derivatives. A collapsed seed opens along the native direction
`(0.6, 0.8)`. The damped iteration weights independent coordinate groups
by their member counts and uses the solved Jacobian's local rank to count
degrees of freedom. An unsuccessful solve returns the original positions.
The dense path supports up to 128 distance rows and 64 participating free
coordinates. Difficult systems may need a seed near the intended branch.
General constructive seeding, conflict attribution, sparse solves, and
singularity analysis are later work.

The same SolidCraft capture now exercises 11 cases, including a free
length, a length with horizontal alignment, two coupled lengths, zero
distance, and conflicting anchors. Release TUnit covers the captured
coordinates and freedoms, a collapsed start, dependent rows, inconsistent
lengths, and cancellation. The Sketch tests run independently of the
Geometry native reference harness.

## Batch 02b

`DistanceX` and `DistanceY` port the absolute coordinate-difference
rows from `solver.rs`. A zero dimension joins only the measured
coordinates. A positive dimension opens from equal coordinates towards
the positive axis from the first point to the second. An established
side supplies the local derivative. This batch uses the starting pose
for branch selection. Retaining an authored side through a sequence of
value edits belongs to item 07.

The [native capture](../../tests/Reference/Sketch/point_constraints.solidcraft.json)
adds five cases to the original eleven. It covers a free negative-X
branch, opening an equal Y coordinate, both zero dimensions, and an X
dimension coupled to a Euclidean point distance. The managed
[`Solve` tests](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/SolveTests.cs)
also check that a conflicting alignment preserves the input and that
unmeasured coordinates stay free without consuming the dense solve budget.

Release verification passed all 16 TUnit cases. The parity test compared
the coordinates and degrees of freedom for all 16 native observations.

## Batch 03a

[`SketchSegment2d`](../../src/TedToolkit.Geometry.Sketch/SketchSegment2d.cs)
binds two distinct point indices, following SolidCraft's `add_line_pts` in
`model.rs`. Segments can share an endpoint, and distinct endpoints may
have the same position. The public `Solve` overload takes finite segments
with the point constraints in the same request. Segment horizontal and
vertical constraints reuse the endpoint coordinate equalities. A length
dimension adds the endpoint distance residual from `solver.rs`, with two
coordinate equalities at zero. For a positive length on an exactly
collapsed segment, the length row has zero slope. A solve with that row
alone fails and preserves the input, matching SolidCraft. A point-distance
row uses an opening direction in the same situation.

The result preserves the segment bindings and
[`GetSegmentLength`](../../src/TedToolkit.Geometry.Sketch/SketchSolveResult2d.cs)
reads the length from its points without adding a driving constraint. The
[native capture](../../tests/Reference/Sketch/point_constraints.solidcraft.json)
adds seven cases, including coupled segments with a shared endpoint,
length measurement after a point solve, and failed solves for fixed and
collapsed endpoints. Native measurements use SolidCraft's
`measure_dimension`. The first sixteen observations regenerated unchanged.
Rust test `zero_length_keeps_the_line_constrained` passed. All 18 Release
TUnit cases passed, including comparison of all 23 native scenarios.

## Batch 03b

[`SketchCircle2d`](../../src/TedToolkit.Geometry.Sketch/SketchCircle2d.cs)
binds a center index and an independent radius. The
[`SketchSolveRequest2d`](../../src/TedToolkit.Geometry.Sketch/SketchSolveRequest2d.cs)
entry point combines point, segment and circle operands. A fixed circle
holds both its center and radius. A fixed center point can still carry
a circle whose radius is free.

`Radius` and `Diameter` use the scalar equations in `solver.rs`.
`Concentric` joins the center coordinates and `EqualRadius` shares the
radius variable. A free radius group with no driving dimension takes
the mean of its original radii. With driving dimensions it solves the
weighted scalar equations, treating a diameter row as twice the radius.
The result retains original points and radii on failure. Reading the
radius or measured diameter from the result adds no constraint.

A zero driving radius writes the same `1e-9` floor as SolidCraft.
The managed request also accepts a returned circle at that floor,
so it can be reused in another solve. The nine
[native circle cases](../../tests/Reference/Sketch/circle_constraints.solidcraft.json)
cover free and fixed circles, consistent and conflicting radii and
diameters, concentric and equal circles, coordinate coupling, and the
radius floor. All 23 Release TUnit cases passed. The full native
comparison covered 32 scenarios, including the 23 point and segment
observations, which regenerated byte for byte.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe circle_constraints --output tests/Reference/Sketch/circle_constraints.solidcraft.json
```

## Batch 03c

[`SketchArc2d`](../../src/TedToolkit.Geometry.Sketch/SketchArc2d.cs)
binds a center and two endpoint indices. The arc's implicit
equal-radius row and its radius, diameter, sweep and length rows
share the same coordinates and damped solve as point and segment
distances. A driving sweep changes traversal by swapping the stored
endpoints when its sign changes, following SolidCraft. A failed solve
returns the original bindings, points and circle radii.

Reference measurements use the stored counterclockwise span and its
traversal sign. Length uses the positive span, including SolidCraft's
full-turn length convention when the endpoint directions coincide.
A zero radius can produce a collapsed result whose numerical sweep
depends on endpoint offsets below the solve tolerance.

At an exact half circle, the radius derivative along the chord normal
vanishes. The managed solve lifts the center off the chord for a changed
radius and evaluates rank at a separate lifted pose if needed. A radius
equal to the current half-chord length therefore counts as driving
without moving the solved geometry. Lifts for several arcs with a
shared center still need the full native shared-center strategy.

The [native comparison](../../tests/Reference/Sketch/arc_constraints.solidcraft.json)
covers ten cases, including a long arc, signed sweep and rollback,
two exact-half-circle cases, equal endpoint directions, and a zero
radius. The zero-radius comparison checks collapse and degrees of
freedom. Sweep comparisons apply to noncollapsed radii. Both relevant
Rust regressions passed, including
`a_radius_dimension_on_an_exact_half_circle_drives_the_sketch` and
`failed_signed_sweep_restores_arc_orientation_and_coordinates`.
All 27 Release TUnit cases passed across 42 captured SolidCraft scenarios.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe arc_constraints --output tests/Reference/Sketch/arc_constraints.solidcraft.json
```

## Batch 03d

A finite segment can drive its angle about the positive X axis.
[`SegmentRelation2d`](../../src/TedToolkit.Geometry.Sketch/SegmentRelation2d.cs)
adds a driving angle between two ordered segments, including SolidCraft's
opposite-direction reference flag. The residuals wrap through ±π.
The single-segment angle uses the input length for scaling and leaves
an exactly opposite starting direction with the native small rotation
before the first iteration. Reference measurements can unwrap the
axis angle about a supplied angle or return the included angle within
one positive revolution.

The same rows solve parallelism, perpendicularity, collinearity and
equal lengths. Parallel and perpendicular rows use the normalized cross
and dot products from `solver.rs`. Collinearity adds a signed line gap
for each endpoint of the second segment. All rows participate in the
same solve and rank calculation as the existing point, segment and arc
dimensions. A failed solve retains the input geometry. This slice
covers finite segments. Infinite construction references and continuation
during edits remain separate items.

The [native observations](../../tests/Reference/Sketch/segment_constraints.solidcraft.json)
cover twelve cases, including a fully constrained rectangle, opposite
parallel directions, a short reference segment, a collapsed parallel
operand, and failed collinearity between fixed segments. The upstream
`fully_constrained_rectangle` regression passed. All 30 Release TUnit
cases passed across 54 captured SolidCraft scenarios.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe segment_constraints --output tests/Reference/Sketch/segment_constraints.solidcraft.json
```

## Batch 03e

The [planar round-center retry](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.RoundSeeds.cs)
adapts the anchored construction in SolidCraft's `loci.rs`. For a
stalled solve with coincident centers, known radii, and one fixed
center, the required center separation supplies a circle. Fixed
point distances and point-on-curve or point-to-curve distances
supply extra circles or lines. The retry uses the verified
[circle pair](../porting/circle-pairs.md) and
[projected line](../porting/radial-intersections.md) operations.
The full component's residuals must distinguish one candidate from
the other intersections before it may seed the nonlinear solve.
The solver still checks all equations and rolls back failed poses.
This batch uses fixed anchors for one movable center. Batch 03f
extends recovery to indirect anchors and curve-pair constraints.

The [native curve-pair observations](../../tests/Reference/Sketch/curve_pair_constraints.solidcraft.json)
add seven cases. They compare two-dimensional separations, crossing
gaps, a moving radius-driven arc, a fixed arc with a line anchor, a
tangent intersection, and an ambiguous reflection that keeps the
original pose. Three fixtures begin with zero residual in every
anchor equation and coincident round centers, so the derivative-only
step cannot move the center. The [dimension-edit observations](../../tests/Reference/Sketch/dimension_edits.solidcraft.json)
verify that edits keep both authored sides of a gap and restore the
last accepted geometry when the new gap is unreachable.

All 200 managed Release tests and all 12 upstream
`circle_edge_tests` passed. The 23 reference files contain 259
observations at the pin.

## Batch 03f

Round pairs supply additional retry loci from center-to-center distances
and from line-to-round gaps or tangency. A round tangency reads the
internal or external branch from the reference pose. If the fixed
anchors cannot seed a retry, the solver can place a point where the
available loci agree and use that point as an anchor for subsequent
placements. The retry can recover a pair with two initially movable
centers. Line intersections use the verified
[`Line2d.TryIntersect`](../porting/line-geometry.md) operation.

SolidCraft uses this construction as part of its general cluster solver.
Sketch uses it within a failed nonlinear component, with bounded work,
bound coordinates and known round radii. Candidate intersections must
agree with the available loci.
Batch 05e extends the retry to carry the authored side when placed
anchors move. Every seeded pose still goes through the same
nonlinear solve and rollback checks.

Four [pinned comparisons](../../tests/Reference/Sketch/curve_pair_constraints.solidcraft.json)
cover additional round-gap anchors, a line-to-circle tangent anchor,
indirectly determined centers and points, and an ambiguous indirect
layout that retains the original geometry. All 200 managed Release
tests and 12 upstream `circle_edge_tests` passed. The 23 reference
files contain 263 observations.

## Batch 04a

[`PointCurveConstraint2d`](../../src/TedToolkit.Geometry.Sketch/PointCurveConstraint2d.cs)
addresses a point and a segment or arc. Point-on-curve uses the
supporting line or circle, as in SolidCraft. Point-along and midpoint
use the stored span. An arc midpoint uses half of the arc length.
Fractional measurements on a reversed arc use its stored span,
matching the native `point_along` entry point. A segment midpoint
keeps both endpoint derivatives when the segment starts collapsed.

A line-distance dimension drives the unsigned perpendicular gap, with
a signed row at zero. A linear diameter drives twice that gap.
Point symmetry holds the midpoint of the pair on its reference axis
and their difference perpendicular to the axis. The shared solve
assigns lower motion cost to points placed on a curve and higher
motion cost to mirror-axis endpoints, following SolidCraft's weights.
Reference measurements expose the point at a fraction and the unsigned
line distance through the solve result.

The [native observations](../../tests/Reference/Sketch/point_curve_constraints.solidcraft.json)
cover fourteen cases, including a point outside an arc's stored span,
long-arc and collapsed-segment midpoints, a movable arc endpoint driven
by a fixed midpoint, and zero and unsigned line distances. Native
regressions `zero_distance_to_line_matches_point_on_line` and
`midpoint_symmetry_point_on_curve_arc` both passed. All 33 Release TUnit
cases passed across 68 captured SolidCraft scenarios.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe point_curve_constraints --output tests/Reference/Sketch/point_curve_constraints.solidcraft.json
```

## Batch 04b

Point-on-curve and point-along now accept a circle address. A circle's
fraction starts on the positive X axis and advances counterclockwise.
The solver binds a free circle radius to the same Jacobian as its
center and the constrained point. An equal-radius group has one
shared variable. A fixed or dimensioned radius is held, and a free
radius outside the coupled equations retains its freedom. Failed
solves preserve the original points and radii together.

A point-to-round distance uses the supporting circle for an arc.
An outside dimension measures center distance minus radius, and an
inside dimension measures radius minus center distance. The managed
result exposes the same directed gap for reference measurements.

The [pinned native observations](../../tests/Reference/Sketch/round_point_constraints.solidcraft.json)
include a documented boundary difference. When the center and point
are fixed one unit apart and the requested outside gap is three,
SolidCraft reports success and publishes a radius near two and a
measured gap near minus one. The managed solve restricts trial radii
to the nonnegative range and refuses this request. The dedicated
regression checks the refusal and retention of the authored radius.

The nine remaining scenarios match the native solve, including shared
radii, fixed and free dimensions, inside and outside gaps, and rollback.
All 36 Release TUnit cases passed. The cumulative reference set has
78 captured scenarios including the documented difference.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe round_point_constraints --output tests/Reference/Sketch/round_point_constraints.solidcraft.json
```

## Batch 04c

[`CurvePairConstraint2d`](../../src/TedToolkit.Geometry.Sketch/CurvePairConstraint2d.cs)
binds the supporting line of a segment and the supporting circle of a
circle or an arc. The line-to-round gap has inside and outside modes.
Two round curves can drive a separated, crossing, or nested gap. Two
arc caps can drive the overall slot length, the sum of their radii and
center distance. The slot dimension must exceed the cap width. Each of
these dimensions has a corresponding measurement on the solve result.

Tangency uses the supporting geometry when there is no authored
contact. For a shared endpoint or a point tied to both curves by
incidence and coincidence, it uses the directions at the contact
point. A solution must also satisfy the supporting tangency and keep
the round operands from collapsing. Round curves can share a radius
or center across circle and arc bindings. Failed solves retain the
input points and radii.

The [pinned native observations](../../tests/Reference/Sketch/curve_pair_constraints.solidcraft.json)
cover fifteen cases, including a rotated segment, line-to-arc and
round-to-round gaps, internal and external tangency, a contact reached
through two coincidence constraints, two arcs sharing an endpoint,
and contradictory dimensions. The comparison checks remaining freedom,
coordinates, radii, and measurements. Later batches cover free-form
[designated](#batch-04e) and [automatic](#batch-04f) tangency,
[anchored recovery](#batch-03e), and [branch tracking](#batch-07c).

All 39 managed Release TUnit cases passed across 93 captured SolidCraft
scenarios. The 33 selected native regressions for line-circle gaps,
round gaps, and tangency also passed.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe curve_pair_constraints --output tests/Reference/Sketch/curve_pair_constraints.solidcraft.json
```

## Batch 04d

Line symmetry uses two signed distances from the ends of the second
segment to the reflected support of the first. The first segment,
second segment, and reference axis must each have a direction. The
reference axis has the same damping weight as a point symmetry axis.
When a line rotates and changes length, the solver can retry with its
authored length, using an anchored endpoint or the projected authored
midpoint. The retry may choose the published pose when every driving
row still holds. Freedom comes from the driving rows.

The infinite reference in SolidCraft is modeled by the supporting
line through the defining points. Managed horizontal and vertical
constraints tie the relevant coordinate exactly, and the angle row
uses analytic derivatives with a fixed scale from the starting spans.
This keeps the angle residual from shortening a free reference span.
Reference measurements use the same two defining points. Construction
and infinite-line flags are used by the native profile and presentation
layers.

The [updated segment observations](../../tests/Reference/Sketch/segment_constraints.solidcraft.json)
add five line-symmetry cases and two short reference-axis cases. They
cover preserved length with two moving ends or one anchored end, an
explicit length overriding that preference, a movable axis, incompatible
fixed inputs, and horizontal and vertical reference spans of
`6.36e-8` units. The native `many_line_symmetries_solve_in_linear_time`
and `an_angle_keeps_a_short_infinite_reference_horizontal_or_vertical`
regressions passed. Decomposition and large-system throughput remain
under item 02.

The independent Sketch Release build completed with zero warnings.
All 40 managed tests passed, with 100 scenarios captured across seven
pinned SolidCraft reference files.

## Batch 04e

The [contact equations](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.CurveContinuity.cs)
bind tangency to a shared endpoint, an endpoint reached through
coincidence, or a point explicitly constrained onto the other
curve. A designated interior contact on a free-form curve uses its
exact local tangent. The native endpoint form reads a chord for an
ellipse and can omit the tangent row at an interior conic contact.
The managed form requires two regular directions and rejects a
transverse designated contact.

`Smooth` requires two open curves sharing the same endpoint
address. It compares the tangent lines and both components of the
curvature vector. A curvature vector points to the same side even
when the curve is parameterized in the opposite direction. The
solver uses analytic curve jets and the verified
[Frenet-frame calculation](../porting/curve-differential.md).
SolidCraft estimates spline and conic endpoint curvature with
one-sided finite differences. The managed derivatives of the
constraint rows still account for movement of the defining points,
controls, and fit handles.

The [ten pinned comparisons](../../tests/Reference/Sketch/curve_continuity.solidcraft.json)
cover regular contact, coincidence and an authored incidence,
control and fit splines, nonzero curvature at joins, and rollback
for opposite curvature or crossing directions. Managed tests also
verify exact ellipse tangency and refusal at a transverse interior
conic contact. All 211 managed Release tests and three upstream
curvature regressions passed. The 28 reference files contain 307
native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe curve_continuity --output tests/Reference/Sketch/curve_continuity.solidcraft.json
```

## Batch 04f

[Automatic tangency](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.FreeformTangency.cs)
pairs an ellipse, rational quadratic conic, control spline, or fit
spline with a supporting line, a supporting circle, or another
free-form curve. A circular arc contributes its full supporting
circle. The solve uses the signed gap at a stationary point nearest
contact. At an open endpoint it checks the separation and the tangent
direction. SolidCraft interpolates extrema from sampled gaps. The
managed solver brackets stationary points from 24 samples per span
and refines them using exact curve derivatives. For a free-form
target, the closest sampled segment seeds
[`BSplineCurve.SearchClosestPointFrom`](../../src/TedToolkit.Geometry/BSplineCurve.GeometryQueries.cs)
on the target spline. An endpoint projection also supplies its
along-tangent gap. Contact discovery is local to the sampled branches.

The [16 pinned comparisons](../../tests/Reference/Sketch/freeform_tangency.solidcraft.json)
cover moving lines and spline controls, internal and external circle
contacts, an arc support contact beyond its sweep, ellipse-to-ellipse
and spline-to-ellipse contact, open endpoint contact, and rejection of
crossing curves and parallel separated endpoints. The independent
Release build completed with zero warnings, all 212 managed tests
passed, and the upstream ellipse and conic crossing regression
passed. The 29 reference files contain 323 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe freeform_tangency --output tests/Reference/Sketch/freeform_tangency.solidcraft.json
```

## Batch 02c

The [arc solver](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Arc.cs)
collects radius and diameter constraints on semicircles before moving
any centers. Arcs that share both center coordinates contribute to
the same displacement. The solver tests the sum, then the individual
lifts, then the directions that maximize the minimum clearance over
the participating chords. Opposing arcs on one chord use the first
arc in binding order to break the tie. Exact coordinate ties account
for endpoints that follow the center. The rank check lifts a copy of
the pose, which keeps the published geometry at the solved positions.

The [curve-pair solver](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.CurvePair.cs)
can retry a stalled solve with two coincident circle centers, known
radii, and one independently movable relative coordinate. It evaluates
the positive and negative positions at the required center distance.
A candidate seeds a retry when the other driving rows distinguish its
side. The full solve then verifies the resulting geometry. The
positive-distance case with no side indication matches the native
failure and retains the input. The line-gap and line-tangency examples
whose round center starts exactly on the supporting line also match
the native failure and retain the input. General locus construction
and continuation through zero are separate work.

The [updated native observations](../../tests/Reference/Sketch/curve_pair_constraints.solidcraft.json)
add nine cases, including arcs with canceling lifts, multiple chord
directions, and coincident centers resolved by a separate driving
distance. The native `lift_unit_tests`,
`a_radius_dimension_on_an_exact_half_circle_drives_the_sketch`, and
`circle_edge_tests::the_seed_places_them_by_construction` passed.
The independent Release build completed with zero warnings and all
40 managed tests passed. Seven pinned reference files now contain
109 captured scenarios.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe curve_pair_constraints --output tests/Reference/Sketch/curve_pair_constraints.solidcraft.json
```

## Batch 02d

The [component solver](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Components.cs)
groups residual blocks by the free coordinates and radii they share.
It builds that graph from the operands, so a derivative that happens
to be zero at the initial pose still preserves its coupling. Fixed
coordinates and radii can appear in several groups. Exact equalities
that share a free coordinate also share its solver variable. A
coordinate that cancels from both ends of a distance adds no edge.
A block with only fixed measured coordinates is checked directly.

Each component has its own Jacobian, damping loop, recovery attempts,
and iteration budget. The sum of component ranks determines the
sketch freedom. The result publishes geometry only after every
component succeeds, so a failure keeps the whole authored geometry.
The managed dense path covers 128 rows and 64 participating variables
per connected component. [Batch 02g](#batch-02g) adds the sparse path
for larger components.

The [pinned native observations](../../tests/Reference/Sketch/solver_components.solidcraft.json)
cover 150 independent dimensions sharing a fixed anchor, 80 groups
with a shared free radius within each group, 150 distances along a
floating alignment, fixed and free rows on separate coordinates,
radius-only relations on circles with a shared free center, and
whole-request rollback after an independent component fails. The
tests call the public solver in process with independent, read-only
reference data.

The full independent Sketch Release build passed with zero warnings
and all 46 TUnit tests passed. The native
`many_small_components_still_solve`,
`components_too_large_to_solve_fail_instead_of_allocating`, and
`many_line_symmetries_solve_in_linear_time` regressions passed. The
reference set now has 115 scenarios in eight files at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe solver_components --output tests/Reference/Sketch/solver_components.solidcraft.json
```

## Batch 02e

The [solve result](../../src/TedToolkit.Geometry.Sketch/SketchSolveResult2d.cs)
addresses failed driving constraints by collection and zero-based input
index. Nonlinear residuals retain their authored owner and the report
includes each owner once. Independent nonlinear components and constant
rows can contribute to the same report. The attempted pose provides the
residual evidence. The public failure result retains authored geometry.
Collapsed direction and round-operand checks also contribute owners.
A component outside the managed dense budget sets a separate flag.

Exact coordinate and radius joins retain authored ties in a spanning
forest. When fixed values conflict, the report follows the ties
connecting those anchors. A radius group with incompatible fixed
anchors can still be reported alongside violated dimensions in other
radius groups. [Batch 02f](#batch-02f) extends this to independent
nonlinear components. The managed path solves equalities exactly and
reports residuals at its own acceptance tolerance. Marginal or
overdetermined cases can name different constraints from SolidCraft.

The [pinned diagnostics observations](../../tests/Reference/Sketch/solver_diagnostics.solidcraft.json)
cover seven cases across all seven constraint collections. The tests
compare failure status, reported constraint addresses and rollback.
They cover exact point and radius paths, incompatible concentricity,
failed dimensions in separate components, two-row relations, and
collapsed operands for angles and tangency.

The full independent Release build completed with zero warnings and
all 54 TUnit tests passed. The native conflict rollback, collapsed
tangency, infeasible tangent joint, and cancellation regressions
passed. The reference set now contains 122 scenarios in nine files
at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe solver_diagnostics --output tests/Reference/Sketch/solver_diagnostics.solidcraft.json
```

## Batch 02f

An inconsistent exact coordinate or radius group causes the public
solve to fail and retain the authored pose. Independent constant rows
and nonlinear components still run, so a single failure result names
their violated constraints alongside the exact conflict. Components that
read a contradictory scalar are skipped because their residuals would
depend on which incompatible anchor or radius value represents it.

The [pinned diagnostic fixture](../../tests/Reference/Sketch/solver_diagnostics.solidcraft.json)
combines incompatible coincident points and equal radii with a fixed
line length conflict and two incompatible axis distances on an unrelated
free point. The managed and native solves report the same six constraint
addresses and preserve the input positions. Additional managed tests
check propagation through a dependent free coordinate and isolation of
a tangent that reads an inconsistent radius dimension.

The standalone Release build completed with zero warnings and all 160
managed tests passed. The Sketch reference set contains 218 scenarios in
seventeen files at the pin.

## Batch 02g

Larger components store Jacobian rows by their structural operands.
The [sparse damped step](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.SparseStep.cs)
uses minimum-degree ordering and a Cholesky factor with a fixed
pattern during each solve attempt. Sparse rank reduction preserves
the local determination flags. The dense path still handles up to
64 coordinates and 128 rows. The planar entry point now permits up
to 4,000 participating coordinates and 16,000 rows per component,
with additional limits on fill and rank work. [Batch 02h](#batch-02h)
adds dense pivoted recovery for an unusable sparse factor.

All sparse correction attempts in one dimension edit share a budget
of 250,000 participating coordinates summed across trial steps.
Intermediate continuation poses defer large-component rank reporting.
The accepted pose gets the full analysis. A refused edit preserves the
stored pose. Existing redundancy explanation limits remain separate
from solve capacity.

The [native observations](../../tests/Reference/Sketch/large_components.solidcraft.json)
cover successful 2% edits on 40- and 80-module linkages, rollback of a
larger edit on a 20-module linkage, and a 500-slot array whose fixed
instance moves its seed. The managed suite also verifies both
translational freedoms and a numerical target on a floating pattern,
and the reported limit at 4,000 coordinates.

Both upstream long-linkage tests and all five upstream sparse tests
passed. The standalone managed Release build completed with zero
warnings and all 194 tests passed. The Sketch reference set contains
245 scenarios in twenty-two files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe large_components --output tests/Reference/Sketch/large_components.solidcraft.json
```

## Batch 02h

If sparse Cholesky rejects a pivot or produces a non-finite step, the
solver retries the same assembled normal matrix, right-hand side, and
damping in original coordinate order. The fallback uses dense partial
pivoting. A singular pivot or non-finite answer refuses the linear step.
The nonlinear loop can try stronger damping and accepts only a finite
step that reduces the residual cost.

Dense recovery charges square scans and elimination work before it
continues, up to 64 million operations per component. A dimension edit
shares that budget across its trials and substeps. If it is exhausted,
later trials can still use Cholesky. Both factorizations observe
cancellation. The managed limit is separate from SolidCraft's edit
work accounting.

The [pinned recovery observations](../../tests/Reference/Sketch/sparse_recovery.solidcraft.json)
run the native sparse factor and dense elimination on the same nearly
singular system, a rank-deficient system, and a normally scaled system.
They also cover a short live pattern axis that can translate and a
conflicting axis that keeps the authored pose. The managed tests verify
the same recoverable step and stationary rollback, the authored
constraint addresses on conflict, and continued use of the sparse path
after the dense recovery budget is spent.

All five upstream sparse tests passed. The standalone managed Release
build completed with zero warnings and all 198 tests passed. The Sketch
reference set contains 250 scenarios in twenty-three files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe sparse_recovery --output tests/Reference/Sketch/sparse_recovery.solidcraft.json
```

## Batch 05a

[`SketchConic2d`](../../src/TedToolkit.Geometry.Sketch/SketchConic2d.cs)
binds the start, apex and end of a bounded rational quadratic to sketch
points. The shape is the fixed SolidCraft `rho` and maps to control
weights `[1, rho / (1 - rho), 1]`. Existing point constraints can move
any of the three control points.

The [incidence residual](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Conics.cs)
uses signed distance to the bounded span. It uses the verified
[B-spline point drop](../porting/curve-point-drops.md) for the closest
parameter. The native residual uses a chord scan with local refinement.
Both evaluate the signed gap on the span, including its endpoints.
The point-along residual uses SolidCraft's 64-chord length table and
evaluates the resulting parameter on the rational curve. Its Jacobian
accounts for how control motion changes the length table as well as
the position at that parameter.

The [pinned comparisons](../../tests/Reference/Sketch/conic_constraints.solidcraft.json)
cover eight cases. They include an interior drop, a bounded endpoint,
incidence with a fixed X coordinate, a contradictory fixed point, and
both kinds of point relation driving the conic's apex. The managed
dimension-edit API updates the point-along fraction. The native replay
directly updates the relation and solves from the preceding pose.
The same binding and measurement remain available after edits, failures,
and rebinding an unrelated analytic pattern.

All 203 managed Release tests and six pinned upstream conic regressions
passed. The 24 native reference files contain 271 observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe conic_constraints --output tests/Reference/Sketch/conic_constraints.solidcraft.json
```

## Batch 05b

[`SketchEllipse2d`](../../src/TedToolkit.Geometry.Sketch/SketchEllipse2d.cs)
uses the center and authored major-axis endpoint as point operands.
The perpendicular semiaxis is an independent solver variable unless
the ellipse is fixed. It has its own driving dimension and result
measurement. The first semiaxis can be constrained by a point distance.
Equal ellipses contribute one row for each semiaxis. The solver accepts
only positive perpendicular radius trials in the supported range.

Point incidence uses SolidCraft's scaled implicit ellipse residual.
For point-along, the solver reuses the verified rational quadratic
evaluation and the [Batch 05a length table](#batch-05a), mirrored
over the four equal-length quarters. The fraction begins at the
authored endpoint and increases counterclockwise, including when the
perpendicular semiaxis is longer. The Jacobian includes changes in
the axis direction and both semiaxis lengths.

The [pinned comparisons](../../tests/Reference/Sketch/ellipse_constraints.solidcraft.json)
cover a free perpendicular radius, a rotated fixed ellipse, incidence
that determines the radius, a radius edit, fractions in all four
quarters, a moving axis, equal ellipses, and atomic failure with fixed
geometry. The managed solve keeps the binding and the solved radius
through the dimension-edit transaction.

All 204 managed Release tests and six upstream ellipse regressions
passed. The 25 reference files contain 279 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe ellipse_constraints --output tests/Reference/Sketch/ellipse_constraints.solidcraft.json
```

## Batch 05c

[`SketchControlSpline2d`](../../src/TedToolkit.Geometry.Sketch/SketchControlSpline2d.cs)
binds the open or periodic control polygon to sketch points. Open
splines accept the default uniform interior knots or a clamped
expanded knot vector with optional positive weights. Periodic
splines use the uniform chart and repeat the first degree controls
across the seam. The curve is available from the solve result
with its stored parameterization.

Point incidence uses the exact spline point drop and its active
basis. Point-along measures 64 chords per nonempty span and solves
for a point on the exact curve. The implementation uses
[verified point drops](../porting/curve-point-drops.md) and
[Bézier span extraction](../porting/solidcore.md).
For rational quadratics, the length samples use the native span
chart with unit endpoint weights, including the fractional step
between samples. The Jacobian includes the effects of moving
controls on the selected parameter.

SolidCraft has no length-fraction profile representation for some
weighted splines, including a general weighted cubic. Sketch
supports those fractions using the original knot span chart.
The reference compares this path against independently sampled
positions from the pinned native NURBS evaluator. Native constraint
comparisons cover the supported length-fraction profiles.

The [eight pinned cases](../../tests/Reference/Sketch/control_spline_constraints.solidcraft.json)
cover incidence, a moving control, nonuniform knots, unequal
rational weights, an exact weighted-cubic witness, traversal over
a periodic seam, a fraction edit and rollback. All 206 managed
Release tests and 11 upstream control-spline regressions passed.
The 26 native reference files contain 287 observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe control_spline_constraints --output tests/Reference/Sketch/control_spline_constraints.solidcraft.json
```

## Batch 05d

[`SketchFitSpline2d`](../../src/TedToolkit.Geometry.Sketch/SketchFitSpline2d.cs)
binds a natural or periodic cubic to interpolation points and optional
tangent handle points. It uses the verified
[`PlanarSplineFits`](../porting/solidcore.md) cubic spans.
Handles set derivatives in chord-length units, using the mean of the
adjacent chords. The final open handle points backward. A periodic
spline has one handle per non-repeated site.

Point incidence uses a bounded point drop. Point-along uses the native
64-chord table per span. The solver differentiates the fitted geometry
when a site or handle moves. The incidence derivative follows the
same span contact. The length-fraction derivative remeasures the
entire fitted curve.

Distinct periodic endpoint addresses share exact coordinate groups in
the managed solver. SolidCraft uses a closure block and unifies the
accepted endpoint positions after the solve. The managed solver
validates the rebuilt geometry before publishing it, including a
periodic spline affected solely by point relations. Regular spans
preserve their chord-width chart. If a short chord cannot be
represented in that chart, the evaluated spline uses unit-width
spans with the same shape and length samples.

The [ten pinned cases](../../tests/Reference/Sketch/fit_spline_constraints.solidcraft.json)
cover fixed and adjustable natural fits, a fraction edit, open and
cyclic handles, a handle driven by a fraction, and both fixed-point
and collapsed-chord rollback. The managed checks also verify the
first derivative across both periodic seams and the second derivative
for the natural periodic fit. All 208 managed Release tests and
four upstream fit-spline regressions passed. The 27 reference files
contain 297 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe fit_spline_constraints --output tests/Reference/Sketch/fit_spline_constraints.solidcraft.json
```

## Batch 06a

The [solve result](../../src/TedToolkit.Geometry.Sketch/SketchSolveResult2d.cs)
reports determination flags in input order. A point is determined
when both coordinates are determined. A curve is determined when
all its defining points and its independent radius, where applicable,
are determined. Circle-radius flags are also available separately.
Failure results have empty determination arrays because their geometry
is the authored pose. SolidCraft can return flags from the attempted
pose on failure.

[Jacobian analysis](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Analysis.cs)
uses the strongest remaining pivot and identifies coordinates that
stay zero in all null vectors. Exact groups propagate the status to
all members. The analysis uses the lifted semicircle pose when needed.
For a partially constrained system, the solver probes a nearby pose
along a mixture of free directions and corrects it back onto the
constraints. A successful probe of equal rank can clear flags that
only appeared determined at a turning point. The probe keeps the
published geometry and degree-of-freedom count from the main solve.

The [pinned native observations](../../tests/Reference/Sketch/solver_determination.solidcraft.json)
cover exact point and radius groups, anchored and floating components,
an incidence-determined radius, a semicircle whose rank needs a lifted
pose, and a point that stays free at and away from a distance turning
point. They compare the point and curve flags and remaining freedom.

The full independent Release build passed with zero warnings and all
61 TUnit tests passed. The native distance turning point, half-circle
radius, and fully constrained rectangle regressions passed. The
reference set now contains 128 scenarios in ten files at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe solver_determination --output tests/Reference/Sketch/solver_determination.solidcraft.json
```

## Batch 06b

The [redundancy report](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Redundancy.cs)
walks each component's intrinsic rows followed by its driving
constraints. It builds an orthonormal row basis. A constraint is
reported when none of its rows add an independent direction. The
analysis rebinds the original free variables, including exact point
ties and circle-radius dimensions that were eliminated during the
solve. It uses the lifted pose for semicircles and leaves the
published geometry and freedom unchanged.

`ConstraintOrder` carries the original authorship order across the
request collections. The default is family and input index order.
Each reported entry is returned in that order using its original
family and index. Entirely fixed blocks are checked for consistency
by the solver. Components over 400 free variables skip redundancy
analysis independently, as in SolidCraft. A failed managed solve has
an empty redundancy report. The [support and residual queries](#batch-06c)
inspect a single authored constraint.

The [pinned observations](../../tests/Reference/Sketch/solver_redundancy.solidcraft.json)
cover eight cases, including an exact equality cycle, cross-family
ordering, a partly dependent two-row constraint, eliminated radii,
repeated nonlinear lengths, a lifted semicircle, and separate
components across the analysis limit.

The full independent Release build completed with zero warnings and
all 72 TUnit tests passed. Six native regressions passed, covering
the redundancy basis, duplicate dimensions beside a tangent joint,
and a radius dimension on a half-circle. The reference set now
contains 136 scenarios in eleven files at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe solver_redundancy --output tests/Reference/Sketch/solver_redundancy.solidcraft.json
```

## Batch 06c

[`FindDeterminingConstraints`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Redundancy.cs)
examines the selected constraint after the other authored rows of its
component. All its rows must be dependent for the query to return
contributors, including when the selected constraint was authored
first. It uses the same ordered orthonormal basis and lifted
semicircle pose as the redundancy report. The coefficients of the
original admitted rows are recovered by triangular back-substitution
through that basis. SolidCraft uses normal equations for this step.
The returned addresses follow the authored order.

`GetConstraintResidual` measures the maximum absolute driving row at
the supplied pose. Tangency includes the error on the supporting
geometry, including when the directional row at the declared contact
is zero. Measurement uses the supplied pose for both nonlinear rows
and the exact rows normally eliminated by solving. It remains
available on conflicting requests and beyond the explanation budget.
Both queries inspect the supplied geometry without solving it.

The [pinned query observations](../../tests/Reference/Sketch/solver_constraint_queries.solidcraft.json)
cover both members of a dependent pair, a multi-constraint support
path, a partially determined coincidence, a conflicting scalar
dimension, a semicircle, an invalid tangent contact, the explanation
cap, and an unknown address.

The full independent Release build passed with zero warnings and all
82 TUnit tests passed. Four upstream residual and explanation
regressions also passed. The reference set now contains 145
scenarios in twelve files at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe solver_constraint_queries --output tests/Reference/Sketch/solver_constraint_queries.solidcraft.json
```

## Batch 07a

[`SolveAfterDimensionEdit`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.DimensionEdit.cs)
applies numeric changes to the driving dimensions of a previous solved
request. The caller carries forward the accepted geometry and values.
The returned solution remembers the last distance direction across a
zero value. That preserves the authored order of the operand indices.
SolidCraft persists that direction by swapping the operands of an
unsigned dimension at zero.

The solver first attempts the final values from the previous geometry.
It can then advance through bounded adaptive substeps and retry from
the original pose with uniform substeps. Wrapped angles use the
shortest turn. Reversing the sign of an arc sweep is a discrete edit.
The branch check preserves clear signed axis distances, sides of
supporting lines, nested radius order, and turns of triangles
formed by distance dimensions. The managed attempts operate on the
whole request and use the existing nonlinear component budgets.

Rejected edits return the previous points, radii, and arc bindings.
The result identifies deliberate fold rejection by constraint address.
In the nested-circle observation, SolidCraft rejects the orientation
but writes the exchanged radii. The managed transaction retains both
original radii on the same rejection.

The [pinned native observations](../../tests/Reference/Sketch/dimension_edits.solidcraft.json)
cover seven scenarios. They include the negative-axis and aligned
distances through zero, an independent radius rolled back with a
failed dimension, nested order reversal, and a signed arc sweep.
The linkage comparison verifies the reached lengths and both triangle
turns, with an intermediate step required in the managed solve.
The independent Release build completed with zero warnings and all
90 TUnit tests passed. Four upstream continuation and radius-order
regressions passed. The reference set now has 152 scenarios in thirteen
files at the pin.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe dimension_edits --output tests/Reference/Sketch/dimension_edits.solidcraft.json
```

## Batch 07b

`SolveWithPointTargets` adds temporary anchors to the exact coordinate
groups. The normal constraint equations resolve the rest of the sketch,
using displacement damping so a point constrained to a curve can slide
without swinging the curve's endpoints. The returned freedom and
determinacy come from the driving constraints with the anchors released.
If a required target cannot be reached, the result retains the complete
previous pose. In the native failure observation, `solve_with` retains
the target coordinates the probe wrote before invoking it.

`MovePointTowards` uses the design Jacobian's null space in the component
that contains the target. The shortest tangent step for the current
target projection is followed by constraint correction. The search
can try both tangent senses at an antipode and retains only trials that
improve the target error within the existing per-component solve limits.
A fully determined point stays at its solved position. The final pose
must also preserve the currently tracked distance, line-side, radius-order
and triangle branches.

The [pinned native observations](../../tests/Reference/Sketch/point_targets.solidcraft.json)
cover multiple holds, a point sliding on a line, a failed hold, an axis
with one available coordinate, two targets off a circular locus, and a
fully determined point. The managed comparison checks the attained
positions or motion bounds as well as feasibility and unchanged freedoms.
The four native `least_motion_tests` regressions passed at the pin.
The independent Release build completed with zero warnings and all
98 TUnit tests passed. The reference set now has 159 scenarios in fourteen files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe point_targets --output tests/Reference/Sketch/point_targets.solidcraft.json
```

## Batch 07c

The edit guard tracks the order of two points dimensioned along a
supporting line. Endpoints, coincident aliases, point-on-line,
midpoint and point-along relations supply line membership. If one
point belongs to the line, the guard checks the other point's
position for indirect membership, as in SolidCraft's `orients`.
A reversed result names the original distance constraint. The
side guard also covers tangency between a line and a circle or arc.

Feasible point motion checks these branches and the existing axis,
side, radius-order, and triangle branches after each constraint
correction. The per-trial check reads the branches affected by the
moving component. A rejected trial restores the last accepted pose
before the search tries a shorter step or another tangent direction.
A collapsed supporting line makes its stored orientation undefined,
so the feasible search also rejects that trial.

The [point-target reference](../../tests/Reference/Sketch/point_targets.solidcraft.json)
records native feasible movement up to a reversal for an unsigned
line offset and a line tangent to a fixed circle. The probe supplies
the stored-orientation check and a noncollapsed line requirement to
the native motion callback. A third case confirms that a reversed
distance from a mirrored point on a sloped rail satisfies the equations
and that the native stored-side check reports the reversal. The
managed exact target rejects that alternate pose and restores the
previous geometry.

The [dimension-edit reference](../../tests/Reference/Sketch/dimension_edits.solidcraft.json)
adds a transaction changing all 24 lengths in one horizontal chain.
The compared coordinates match through the last endpoint at 90.75.
The native `a_point_a_distance_along_a_linked_line_keeps_its_side`
regression passed. This comparison uses the managed dense path.
[Batch 02g](#batch-02g) verifies the larger native chained-linkage
workloads.

The standalone Release build completed with zero warnings and all
102 TUnit tests passed. The reference set now contains 163 scenarios
in fourteen files at the pin.

## Batch 05e

The [constructive seed](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.TargetAnchors.cs)
starts from fixed or held anchors and propagates placements along
constraint dependencies. Point distances, line lengths, axis
dimensions, round and line incidence, and line offsets supply loci.
Coincidence and located points on segments can transmit an anchor.
When two admissible intersections remain, the previous pose
determines the side of the mirror line in the previous geometry.
The seed selects that side in the moved geometry. This applies to
two circle loci and to one circle and one line. The
[round-center retry](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.RoundSeeds.cs)
uses the same side comparison for indirectly placed anchors.

SolidCraft combines propagation and cluster decomposition. The
managed seed uses bounded propagation and leaves touching and
undetermined placements to the coupled solve. The nonlinear solve
checks the whole sketch and retries from the previous pose if the
constructed start fails.

The [five point-target observations](../../tests/Reference/Sketch/point_targets.solidcraft.json)
cover reversal of two point distances and two driving segment
lengths, propagation through a second intersection, and line
intersections with a distance locus and a fixed circle. Both mixed
cases use a coincident anchor. Managed cases also verify return to the
original geometry when the target returns. All 217 managed Release
tests and all 35 upstream constructive solver tests passed. The 29
reference files contain 328 native observations.

## Batch 08a

[`SolveAfterLinkRefresh`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.LinkRefresh.cs)
updates fixed planar points and circle radii at stable addresses. These
points can be individual links or the defining points of a segment,
circle, or arc. The caller resolves the linked source and supplies
its geometry. Lost and frozen sources keep the last accepted positions
and radii. A refresh keeps the existing curve and constraint addresses.
Use [Batch 08i](#batch-08i) to rebuild a link whose curve layout changed.

The solve compares the direct solution with the stored orientation of
axis dimensions, line offsets and tangencies, nested radii, turns at
distance intersections, and parallel and perpendicular senses. A
failed or folded direct solve triggers an adaptive walk from the
stored solution. A secant predictor carries free points and radii
from the last two accepted poses. A refreshed arc with both endpoints
supplied can interpolate its radius and sweep during the walk. This
keeps the endpoints on one circle at each intermediate solve.

The [pinned native observations](../../tests/Reference/Sketch/link_refresh.solidcraft.json)
cover a point dimensioned from a moving line or point, a corner tied
to two anchors, a tangent to a distant circle and a reshaped arc,
nested circle order, a quarter-turn of linked axes, a point at a
fraction of a changed arc, missing and frozen sources, and a refresh
that makes a corner impossible. Native constructive seeding can
reach the same pose in fewer steps. On an infeasible refresh the
managed result rolls back the whole update, including the fixed
source coordinates. The native observation retains the source
coordinates applied before solving.

All 13 upstream link-side tests and 147 managed Release tests passed.
The standalone build completed with zero warnings. The Sketch
reference set contains 208 scenarios in sixteen files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe link_refresh --output tests/Reference/Sketch/link_refresh.solidcraft.json
```

## Batch 08b

[`SketchPatterns2d`](../../src/TedToolkit.Geometry.Sketch/SketchPatterns2d.cs)
produces ordered circular and rectangular copy slots. At most 500 slots
include the original. The circular builder takes radians and supports
full or partial sweeps, left or right alignment, alternating centered
slots, and reversal. A rectangular row accepts evaluated offsets or
derives them from count and spacing, count and extent, spacing and
extent, or repeating gaps. Each axis can be fixed or follow a directed
sketch segment. An omitted second axis follows the first axis's left
normal, including when the first axis rotates during solving.

Callers bind each placement to the corresponding seed and instance
points using `BindPoint`. The planar solver uses rotation and translation
residuals in both directions. For circular entities with independent
radii, add the regular equal-radius relation alongside the point
bindings. Pattern rows participate in residual inspection, failure
attribution, and re-solving after a dimension change. Stable instance
allocation and removal are covered by [Batch 08c](#batch-08c). The
shared-variable pattern with 500 slots is covered by [Batch 02g](#batch-02g).

The [pinned native observations](../../tests/Reference/Sketch/pattern_constraints.solidcraft.json)
cover circular slot order up to 499 copies with fixed supports,
rectangular rows on a turning segment, nonuniform offsets and equal
circle radii, a fixed instance driving a reference segment or center,
a changed seed dimension, and incompatible fixed pattern points. The
native rectangular probe supplies evaluated offsets to `crates/sketch`.
The managed test derives those offsets from the numeric row settings.

All four upstream Sketch tests filtered by `pattern` and all 157 managed
Release tests passed. The standalone build completed with zero warnings.
The Sketch reference set contains 217 scenarios in seventeen files.

Pattern placements and numeric row rules adapt SolidCraft's
`crates/sketch/src/pattern.rs`, `crates/sketch/src/solver.rs` and
`crates/doc/src/eval.rs`. Copyright (c) 2026 SolidCraft contributors.
See the [SolidCraft notice](../../externals/solidcraft/NOTICE) and
[Apache 2.0 license](../../externals/solidcraft/LICENSE-APACHE).

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe pattern_constraints --output tests/Reference/Sketch/pattern_constraints.solidcraft.json
```

## Batch 08c

[`SketchPattern2d`](../../src/TedToolkit.Geometry.Sketch/SketchPattern2d.cs)
expands selected points, segments, circles, and circular arcs into an
immutable snapshot with generated point and radius relations. A copy
shares a single point for each shared defining point in the original
selection. Copied arcs use the original traversal direction, and copied
circles inherit and solve against the original radius.

Placement changes retain the instance IDs of surviving slots. Retired
slots disappear, and recreating a slot allocates a new ID. A snapshot
can rebind authored constraints from an earlier expansion over the same
base address layout. It keeps constraints attached to surviving copies,
drops constraints that reference retired copies, and preserves authored
order. A detached solve request keeps the expanded geometry and excludes
the generated relations. Expansions and constraint rebinding leave the
earlier snapshot available if the update fails.

SolidCraft persists string entity and constraint IDs across arbitrary
model edits. The managed snapshots expose instance IDs and a mapping
from each original address to the corresponding dense copy address.
Rebinding assumes unchanged base address order and counts. The host
maintains document-wide source identity.

The [native instance observations](../../tests/Reference/Sketch/pattern_instances.solidcraft.json)
cover shrinking and re-expanding an array with an attached dimension,
the shared points and traversal of a mixed analytic selection, and
releasing copies while keeping their geometry. The native probe also
checks that constraints on a retired slot are removed. The managed
suite verifies authored order, remapping of secondary operands and
curve addresses, and preservation of the earlier snapshot after a
refused update.

The four upstream tests filtered by `pattern` passed. The standalone
managed Release build completed with zero warnings and all 165 tests
passed. The Sketch reference set contains 221 scenarios in eighteen files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe pattern_instances --output tests/Reference/Sketch/pattern_instances.solidcraft.json
```

## Batch 08d

[`SolveWithOffsets`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Offsets.cs)
rebuilds single-curve offsets of segments, circles, and circular arcs
at stable sketch addresses. A positive signed distance follows the
left-hand side of a directed source. Round offsets share the source
center and hold derived radii or endpoints during solving. The source
center retains its own freedom. The geometry uses the verified Core
[analytic simple offset operations](../porting/simple-offset.md).

The candidate first solves the source without attachments to the old
outputs. It rebuilds offsets in dependency order, holds the rebuilt
geometry while solving its attachments, and reports freedoms from the
accepted pose. The parallel relation between an offset segment and its
source is implicit. Callers pass the candidate constraints and signed
distances with the last accepted solution to preserve its pose on
failure. A collapsed or out-of-range offset reports the output address.
Failure in an attached constraint reports its original authored address.

The [pinned observations](../../tests/Reference/Sketch/offset_associations.solidcraft.json)
cover a line rotation with an attached point, an edited circle center
and radius with a signed distance, a reversed arc following a translated
source, a collapsed circle, dependent line offsets, and a source length
edit initially blocked by its old offset. The managed tests also verify
atomic rollback across independent outputs and freedom of a shared arc
center.

Managed candidates use a source-first solve for single-curve offsets.
SolidCraft's document layer can try its source-only retry after a direct
solve. [Batch 08h](#batch-08h) covers walking held geometry through
intermediate poses. [Batch 08e](#batch-08e) covers joined offsets with
stable topology.

The 35 upstream tests filtered by `offset` passed. The standalone
managed Release build completed with zero warnings and all 173 tests
passed. The Sketch reference set contains 227 scenarios in nineteen files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe offset_associations --output tests/Reference/Sketch/offset_associations.solidcraft.json
```

## Batch 08e

[`SolveWithOffsetChains`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Offsets.cs)
rebuilds ordered segment and circular-arc chains at a shared signed
distance. Open chains retain their outer ends, and closed chains join
across the seam. A joint uses the nearest crossing of the two supporting
curves. When roots are equidistant, it prefers the one that shortens
both spans. Explicit round bindings connect separate ends around a
shared source corner. Point and curve indices remain stable for the
constraints attached to the offset.

Joins use the verified Core [planar-line](../porting/line-geometry.md),
[line-circle](../porting/radial-intersections.md), and [circle-pair](../porting/circle-pairs.md)
intersections. Near-tangent roots use the Core tolerances. The rebuild
checks that trimmed straight spans preserve their direction and rejects
self-crossing results from simple closed sources. As in the native
implementation, the pairwise self-crossing check applies up to 1,000
spans. Outputs are committed only after the chain and its attached
constraints solve together.

The [native chain observations](../../tests/Reference/Sketch/offset_chains.solidcraft.json)
cover a distance edit with an attached point, line–arc trimming,
equidistant arc crossings, a bound round, a closed rectangular inset,
and rollback when a narrow closed inset crosses itself. The caller
supplies the round bindings. Automatic creation and retirement of
corner roles for tangent-continuous convex sources is covered in
[Batch 08f](#batch-08f).

All 35 upstream tests filtered by `offset` passed. The standalone
managed Release build completed with zero warnings and all 179 tests
passed. The Sketch reference set contains 233 scenarios in twenty files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe offset_chains --output tests/Reference/Sketch/offset_chains.solidcraft.json
```

## Batch 08f

[`SketchConvexOffset2d`](../../src/TedToolkit.Geometry.Sketch/SketchConvexOffset2d.cs)
builds offsets of tangent-continuous convex segment and circular-arc
boundaries. It checks total turning, orientation and the whole-boundary
normal support of the result. At the radius threshold, it retires an
arc between straight supports and extends the two lines to their common
corner. Both reserved endpoint roles persist at that corner. The arc
uses the same role ID when its radius becomes positive again. The
support calculation uses local coordinates and the verified Core line
intersection.

`TryRefresh` rebuilds from the supplied source pose, remaps authored
curve operands, and solves attachments. A constraint or a supplied
dependent association that references a retiring arc refuses the update.
A point constraint on a reserved node survives retirement. `Detach`
releases the offset endpoints and copies the centers of active arcs so
the released geometry stays independent of later source edits.

SolidCraft owns the topology and dependency graph in its sketch document.
The managed association works on immutable snapshots over a stable base
address layout. The caller can restore saved role IDs and supplies the
current source pose and dependent curve addresses. Automatic upgrade of
legacy serialized records and document-wide association discovery remain
host responsibilities.

The [native observations](../../tests/Reference/Sketch/convex_offset_topology.solidcraft.json)
cover retirement and resurrection, clockwise traversal at the exact
radius threshold, compacted curve addresses, refusal of retirement with
live constraints or dependents, a rotated and translated support,
detachment, and an inset that eliminates the entire region.

All nine upstream offset topology tests passed. The standalone managed
Release build completed with zero warnings and all 187 tests passed.
The Sketch reference set contains 241 scenarios in twenty-one files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe convex_offset_topology --output tests/Reference/Sketch/convex_offset_topology.solidcraft.json
```

## Batch 08g

[`SketchPattern2d.Instantiate`](../../src/TedToolkit.Geometry.Sketch/SketchPattern2d.cs)
copies rational quadratic conics, ellipses, control splines, and fit
splines. A slot reuses one transformed point for all bindings that
share its seed. Copied fit handles follow the same transform. Conic
shape, spline degree, knots, weights, and periodicity accompany the
binding. An ellipse's axis points follow the point equations. A
separate radius equation constrains only its perpendicular semiaxis,
as SolidCraft's `PatternRadius` does.

The managed association rematerializes immutable shape data from the
current base geometry. SolidCraft refreshes those fields in its
mutable sketch. Resizing preserves surviving slot IDs and remaps all
four curve address families. Removing the association releases the
generated radius and point equations.

The [native comparison](../../tests/Reference/Sketch/pattern_instances.solidcraft.json)
rotates all four curve types through a quarter turn, edits the conic
shape and the ellipse's perpendicular semiaxis, and verifies shared
points and fit handles. Managed cases also verify remapping a
surviving ellipse dimension and spline attachments, and releasing the
copied radius. All 219 managed Release tests and the four upstream
pattern tests passed. The 29 reference files contain 329 native
observations.

## Batch 08h

When an analytic offset rebuild leaves the direct attachment solve
infeasible or folded, the [continuation](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.OffsetContinuation.cs)
walks temporarily held sources and outputs from the accepted pose
to the rebuilt geometry. It shares the link solver's adaptive steps,
secant predictor, and orientation checks. Round anchors can vary in
radius. Held arc endpoints can follow a change of radius and sweep
together. The intermediate solves defer rows whose operands are
held by the offset association. The final solve restores the
authored rows, releases the source holds used during attachment,
and checks the derived geometry again.

SolidCraft walks a temporary copy of the sketch and restores its
driving constraints at the end. The managed path uses the supplied
final driving values for mixed attachment rows during the walk.
It reports accepted intermediate poses through
`OffsetContinuationSteps` and retains the previous geometry if the
complete solve fails. Bindings stay stable during a walk.

The [three native comparisons](../../tests/Reference/Sketch/offset_associations.solidcraft.json)
cover a tangent circle following a 150° source turn, the same
attachment following a distance-only edit, and an endpoint tangent
following a rotating offset arc. A managed test also verifies atomic
rollback when an attachment's intersection disappears during the
requested change. All 223 managed Release tests and all 35 upstream
tests selected by `offset` passed. The 29 reference files contain
332 native observations.

## Batch 08i

[`RebindProjectedLink`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.LinkRebuild.cs)
replaces a resolved planar projection, remaps authored geometry and
constraints, and returns the current linked addresses for later
refreshes. Named whole edges can keep their identity through a change
of curve representation. A reversal changes an offset source's
traversal. A shortened segment can retain supporting-line incidence
while retiring its extent-dependent dimensions and cut-off vertices.
An unmatched point used by authored geometry becomes a free point at
its last position.

Concentric circles are paired by radius order. If the number changes,
pairings prefer referenced circles and minimize radius movement. A
circle is paired only where all best pairings agree. A complete
stored split circle retains its arc pieces when the new projection
supplies a single circle. A spline whose ends and trace agree with a
stored arc can recover that arc. When only the supporting circle
remains, radius dimensions and endpoint incidence follow the circle
and sweep dimensions retire.

The managed API reports old and current addresses and removed
constraint addresses. It receives projected geometry and named
matches from its caller. It leaves the old request available until
the caller solves and accepts the new one. SolidCraft also owns
source discovery, document IDs, and the state of the link. See
[Batch 08k](#batch-08k) for topology checks on complete face projections.

The [eight native comparisons](../../tests/Reference/Sketch/link_rebuild.solidcraft.json)
cover a chamfer that shortens an edge, a reversed named spline that
becomes an arc, concentric order and ambiguity, saved arc pieces,
recovery of a saved arc from its spline projection, arc-to-circle
constraint conversion, and coalescence of a legacy line pair used by
an offset. Managed tests also exercise an unmatched shared endpoint,
a shortened single edge, and a second refresh of a split circle.
The independent Release build completed without warnings, all 233
managed tests passed, and all 61 upstream link identity tests passed.
The 30 reference files contain 340 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe link_rebuild --output tests/Reference/Sketch/link_rebuild.solidcraft.json
```

## Batch 08j

[`SketchFreeformOffset2d`](../../src/TedToolkit.Geometry.Sketch/SketchFreeformOffset2d.cs)
builds a fixed cubic fit spline from the directed normal offset of a
conic, ellipse, control spline, or fit spline. It uses exact rational
Bézier spans from Core and Core's natural or periodic cubic fit.
Conservative derivative bounds certify a maximum distance of 0.002
sketch units over the full curve. The certificate also checks tangent
regularity and separates the fitted spans to reject self-intersecting
outputs. The computation refuses a result if it cannot establish those
conditions within the subdivision and work limits.

A refresh holds the accepted source pose while solving constraints on
the derived curve and its fit sites. Fit-site refinement appends new
points and reuses the old point addresses at corresponding dyadic sites.
Both the offset and the attachment solve must succeed before a refresh
returns a replacement. The caller keeps the accepted snapshot when
refused. For an offset of an offset, the caller supplies the new
upstream snapshot. Its source piece count may increase by a power
of two. Downstream fit-site roles survive this refinement and the
returned request carries the constraints at their new point addresses.
The managed snapshot uses request addresses. Native SolidCraft stores
association and point roles by document ID. See [Batch 08l](#batch-08l)
for trimming and mixed-piece chains.

The [six native comparisons](../../tests/Reference/Sketch/freeform_offsets.solidcraft.json)
cover ellipse refresh, a reversed rational conic, both spline families,
refusal at an inward cusp, and downstream bindings after upstream
refinement. The geometric comparisons check directed endpoints and
witnesses because the two fits can choose different site counts.
Managed regressions also cover site insertion, attachment rebinding,
rollback, and a nonsmooth joint. A clean Release rebuild completed
without warnings and all 241 managed tests passed.
The pinned SolidCraft suite passed all 20 free-form offset tests.
The 31 Sketch reference files contain 346 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe freeform_offsets --output tests/Reference/Sketch/freeform_offsets.solidcraft.json
```

## Batch 08k

[`TryRebindProjectedFace`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.LinkRebuild.cs)
checks a complete analytic face projection for crossing, overlapping,
or ambiguously touching boundaries. Shared endpoint indices establish
the boundary walks, apart from the support centres of circular arcs.
The classifier uses analytic line and round intersections, ray
containment, and nesting depth. Intersections at a genuinely shared
corner are allowed. The last coordinates of a shared-corner face are
retained through sub-merge movement.

An unnamed face with the same number of points and curves matches
boundaries by depth, primitive counts, and boundary size and location.
Within each matched boundary, center and endpoint roles and incident
line directions restrict the candidate point pairs. A matched
shared-point graph rebinds whole curves and the constraints and offsets
that refer to them. An equal claim between sibling holes refuses the
update and leaves the last request available.

SolidCraft discovers the new face and stores its lost-link state. The
managed entry point takes resolved geometry and returns a refusal to
its caller. It applies the bounded analytic matcher up to 512 points
and 512 curves per projection. Named links and actual changes to the
number of entities use the existing topology rebuild after validating
the incoming analytic boundary. Open projections use the generic link
entry point.

[Ten native comparisons](../../tests/Reference/Sketch/link_rebuild.solidcraft.json)
cover reordered nested rectangles and rounded boundaries, a stationary
hole built from two arcs, a shared corner with noise and actual motion,
ambiguous siblings, tangencies, crossings at different scales, and a
small self-intersection next to a long edge. The strict Release build
completed without warnings and all 251 managed tests passed. All 61
SolidCraft link identity tests passed. The 31 Sketch reference files
contain 356 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe link_rebuild --output tests/Reference/Sketch/link_rebuild.solidcraft.json
```

## Batch 08l

[`SketchFreeformOffsetChain2d`](../../src/TedToolkit.Geometry.Sketch/SketchFreeformOffsetChain2d.cs)
offsets ordered, directed lines, circles, arcs, ellipses, conics, and
splines. It consumes Core's [exact Bézier extraction and one-sided jets](../porting/solidcore.md),
[curve extraction](../porting/curve-parameterization.md), and
[exact circular splines](../porting/curve-circular-factory.md). A
positive distance follows the left normal. The raw path connects
pieces with circular turns. At stationary handles the planner can
replace a short tail with a chord whose control hull bounds the
deviation. The fit reserves 0.0005 of the 0.002 sketch-unit tolerance
for that replacement.

Crossing candidates come from bounded chord sampling and are refined
against the normal-offset curves. A source-distance witness selects
which runs to keep between crossings. The surviving outward corners
stay circular. The other runs use a natural cubic fit, or a periodic
fit for a smooth closed seam. Each fitted span has a whole-interval
normal-offset certificate. A separate convex-hull proof allows
contact at shared output nodes and rejects unresolved intersections.

`TryRefresh` retains arc and spline addresses, shared endpoints, and
fit-site addresses carried over in order. It appends new sites and
refuses updates that change the output topology or retire a site
referenced by an authored constraint. The expanded request and the
attachment solve are accepted together. Refusal leaves the previous
snapshot usable. The managed API returns snapshot-relative addresses
and a Boolean refusal. SolidCraft keeps document IDs, discovers
associations, and reports bend and fitting details. Callers use
`SketchFreeformOffset2d` for a single linked spline or
`SketchFreeformOffsetChain2d` for mixed and trimmed output.

[Eight native comparisons](../../tests/Reference/Sketch/freeform_chain_offsets.solidcraft.json)
cover rounded and trimmed spline-line chains across a distance change,
reversed line–arc–conic traversal, a smooth periodic seam, a stationary
tail, an open hairpin, a closed notch, and refusal of a chain gap.
Managed tests check the output kinds, geometric witnesses, shared
nodes, attachment continuity, and rollback if the topology or a
driving constraint conflicts with the new result. The 32 Sketch
reference files contain 364 native observations.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe freeform_chain_offsets --output tests/Reference/Sketch/freeform_chain_offsets.solidcraft.json
```

## Batch 09a

[`SolveWires`](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.Wires.cs)
fits spatial points and straight wires in one coordinate frame.
Coincidence and fixed positions are reduced exactly. Axis alignment,
point-on-line, lengths, signed axis distances, line angles, parallelism,
perpendicularity, collinearity, equal lengths, and fixed-plane relations
are grouped over the free point classes they read. Reference dimensions
measure the fitted geometry without contributing solve rows or taking
away freedoms.

The [wire equations](../../src/TedToolkit.Geometry.Sketch/SketchConstraintSolver.WireEquations.cs)
adapt `WireConstraintKind::residuals` in SolidCraft's
[`wire_solve.rs`](../../externals/solidcraft/crates/sketch/src/wire_solve.rs).
They use Core's `ConstraintGeometry3d` for line and plane residuals
and seed `ConstraintDual` once per distinct point class read by the
relation. Each component has a damped numerical solve with a bounded
step and deterministic nudges for zero-gradient starts. Rank is counted
after trying all components. The dense limits match the native
1,500 free coordinates and 3,000 rows per group. The managed work limit
uses conservative estimates for its dense elimination and rank work.

Incompatible fixes name the later conflicting constraint. A failed
component retains its input points. Independent groups commit their
solutions, and a collapsed segment rolls back the fit points that could
not be rebuilt. Unsolved or uncounted groups contribute an upper estimate
to the freedom count, and `FreedomCountComplete` identifies that report.
Spatial diagnostics and point results have no dependency on planar state.

The [pinned native cases](../../tests/Reference/Sketch/wire_constraints.solidcraft.json)
cover a fixed joined corner, projection onto a far oblique line,
driving and reference dimensions, fixed-plane and line directions,
conflicting anchors, independent success after a conflict, segment
collapse, and the oversized connected group. The managed tests compare
positions for determined or isolated motion. They compare direction and
measured angle for the underconstrained angular cases, where the native
and managed solves may take different paths to a feasible point.
All 51 native spatial solver regressions passed at the pin. The
standalone managed Release build completed with zero warnings and all
114 tests passed. The complete Sketch reference set contains 174
scenarios in fifteen files.

```powershell
dotnet run --project build/Geometry.Reference -c Release -- sketch --probe wire_constraints --output tests/Reference/Sketch/wire_constraints.solidcraft.json
```

## Batch 09b

[`WireArc3d`](../../src/TedToolkit.Geometry.Sketch/WireSolveRequest3d.cs)
binds the start, through and end fit points of a spatial arc. The solve
supports driving and reference radii, equal radii, point membership on
the supporting circle, and tangency at selected line and arc endpoints.
The tangent rows require contact and the outgoing continuation of the
arc, including when the line starts on the opposite side of its contact.
Both arc orientations and circle membership use Core's derivatives.
Equal-radius constraints can read eighteen distinct coordinates.

The output carries Core `CircularArc3d` geometry rebuilt in input arc
order. The rebuild applies the native minimum chord, collinearity and
radius checks in [`wire.rs`](../../externals/solidcraft/crates/sketch/src/wire.rs).
Rejected point classes and groups roll back before arc geometry is
published. Independent groups retain their successful motion. The
managed freedom count omits the numerical rank of rolled-back groups.
The native failure report includes the midpoint's two point-on-line
equations measured before its arc failed to rebuild.

The [pinned spatial observations](../../tests/Reference/Sketch/wire_constraints.solidcraft.json)
add eight cases. Two tangency cases compare the endpoint contact, the
outgoing direction and the fixed arc geometry. Two membership cases
exercise motion of the point and motion of the arc, including placement
outside the finite sweep. The radius cases exercise fixed ends, two
driven semicircles, and six free fit points. The collapsed arc comparison
checks restored geometry, failure attribution and independent motion.
All 51 native spatial solver regressions and all 122 managed Release
tests passed. The standalone build had zero warnings. The complete
Sketch reference set contains 182 scenarios in fifteen files.

## Batch 09c

[`WireReference3d`](../../src/TedToolkit.Geometry.Sketch/WireReference3d.cs)
supplies fixed point, supporting line, supporting circle, and model-plane
operands. Included model geometry supplies the current point or exact line
or circle. Planar point, segment, circle and arc bindings map from a planar
solve result through its component placement. Core provides the plane
mapping and the three points used to represent a supporting circle.

The managed solver addresses external sources by stable request slots.
The caller resolves model identifiers and refreshes those slots when a
body or sketch moves. The spatial solve uses the supplied geometry as
constants. A coincidence with a fixed point anchors its moving point
class. The fixed source stays out of the variable count and out of group
connectivity and rollback. A conflicting anchor rejects its dependent
moving group, and independent groups still commit.

Unavailable geometry or incompatible component and world spaces make a
driving constraint fail by its original index. Other available equations
still run. An unavailable reference dimension returns an undefined
measurement. A world-space wire can still use an inline plane expressed
in its own coordinates.

The [pinned native observations](../../tests/Reference/Sketch/wire_constraints.solidcraft.json)
add eight cases covering an included edge's endpoint and line, a circular
edge, placed and unplaced planar operands, a resolved and unresolved model
face, a world-space mismatch, a moved reference conflicting with a fix,
and an unavailable reference dimension. The native spatial solver suite
passed all 51 tests at the pin. The standalone managed Release build
completed with zero warnings and all 129 tests passed. The Sketch
reference set now contains 190 scenarios in fifteen files.

## Batch 09d

`WirePointTarget3d` seeds the point's coincidence class at the requested
position. An authored fixed position or a fixed point reference takes
precedence. The group first adds a temporary position preference. If
that attempt violates a driving relation, the solver restarts from
the requested pose with the preference released. The freedom count
uses the design equations. Input fit points remain available for a
rejected group or curve rebuild.

[`WireSpline3d`](../../src/TedToolkit.Geometry.Sketch/WireSolveRequest3d.cs)
binds spline fit points or controls. A control spline uses a clamped
uniform knot vector at the authored degree, reduced for a smaller
control net. A fit spline uses the centripetal Catmull–Rom intervals,
reflected endpoint neighbors when open, and wrapped neighbors at a
closed seam. The Sketch recipe derives cubic Bézier handles and
uses Core's `BSplineCurve` for representation and evaluation. The
normalized domain retains the ratios of the centripetal intervals.
The result exposes exact rebuilt curves.

Rebuilds check neighboring point separation and the 24 sample positions
per span used by SolidCraft. Failed rebuilds reject affected classes and
groups before publishing the geometry. The managed freedom estimate
omits rank from a rolled-back spline group, as it does for arcs.

Eight [pinned spatial observations](../../tests/Reference/Sketch/wire_constraints.solidcraft.json)
exercise a held joint, a released target, two control spline layouts,
open and closed fit splines, neighboring controls collapsing, and a fit
spline whose samples leave the supported spatial range. The managed
comparisons check all native sample positions on the resulting spline
spans. All 51 native spatial solver regressions passed at the pin.
The independent Release build completed with zero warnings and all
137 managed tests passed. The Sketch reference set contains 198
scenarios in fifteen files.

## Current-pin offset, link and trim cases

Wave 2K4c compares three groups with the revision in the
[active ledger](../porting/solidcore-0c742e1.md). The pin at the top
of this page records the earlier cumulative baseline.

### A chamfer disappears during offset

Call `SketchConstraintSolver.TryReduceOffsetChain` before you assign
output addresses. Supply an ordered walk, the signed offset and the closed
flag. For a closed walk, keep at least three pieces. For an open walk,
keep at least two and retain the terminal segments. The reducer tests
one line between two surviving neighbors, removes it when the new
joints overrun it, then recomputes the walk before removing another.
If a line fits again on refresh, inspect `FailingOffsets` and rebuild
the affected association to include that line.

[Short offset cases](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchShortLineOffsetParityTests.cs)
follow `crates/engine/src/cmd/sketch_modify.rs::without_overrun_lines`,
`solidcore/crates/cad-geom/src/sketch.rs::line_copy` and
`crates/sketch/src/offset.rs::refresh_analytic_offsets`.
The five-source example offsets the chamfered rectangle inward by 4.5.
The surviving rectangle has corners at (4.5, 4.5) and (57.5, 43.5).
The original order, a rotated walk and the opposite direction with the
opposite sign give the same physical cuts. Outward motion preserves the
chamfer. Complete collapse and revival exercise refusal and rollback.

### A new seam preserves references to the old circle

`SketchConstraintSolver.TryRebindProjectedFace` keeps the saved arc
partition when the original and replacement unnamed, closed boundaries
describe one turn of the same circle. Both sides must have 2 to 512
arcs. Each end must have exactly one successor and one predecessor by
position. Center and radius use `1e-8 * (1 + radius)`; total sweep uses
`1e-8` radians. Named projections keep their explicit references.

[Circle partition checks](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/ProjectedCirclePartitionParityTests.cs)
follow `crates/sketch/src/link.rs::saved_circle_partition` and
`solidcore/crates/cad-geom/src/sketch.rs::same_closed_arc_circle`.
The four saved quadrants keep their point addresses when the projected
circle becomes two arcs with a seam at (1.2, 1.6). The test solves the
refreshed snapshot and rechecks the dependent offset. Open links,
repeated arcs, two turns and changed radii exercise the other paths.

### A spatial cut rebinds constraints to surviving tips

Pass a preselected fractional interval to `SketchConstraintSolver.TrimWire`.
For example, removing [0.25, 0.75] keeps the first quarter of the original
segment or arc and creates a second piece for its last quarter. Use
`PointMap` and `ConstraintMap` to look up the new indices. A value of
−1 marks a retired item. Endpoint relations follow the piece containing
the tip, while a whole-curve contact stays with the original survivor.
Use `IsWireEndHeld` before moving a tip and `FindWireCornerConflict`
to locate an existing corner relation.

[Wire edit checks](../../tests/TedToolkit.Geometry.Sketch.Tests/SpatialWireTrimParityTests.cs)
follow `crates/sketch/src/wire_modify.rs::{trim_drawn_wire,remap_trim_constraints,wire_end_is_held}`
and the preflight in `wire_fillet.rs::fillet_drawn_lines`.
They cover arc fit-point replacement, tangent operand ordering, reference
addresses, plane contacts and equal-length refusal after splitting.
The caller supplies the interval and any later fillet construction.

The 2K4c Release build passed 300/300 Sketch cases with no skips.
The [migration ledger](../porting/solidcore-0c742e1.md#wave-2k4c--sketch-circle-identity-offset-overrun-and-spatial-edits)
records the exact shared Geometry assembly and report hashes.
