# Rolling-ball spines from B-rep edges

`Brep.TryTraceRollingBallSpine` takes one sharp shared edge and a positive constant
radius. The two radial occurrences identify the support charts and the shell
orientations. The inward directions distinguish a convex edge from a concave
edge. The solver starts at the authored edge trims, grows the radius from zero,
and follows the intersection of the signed offsets in the moving normal plane
of the source edge.

`RollingBallSpine3d` preserves the edge interval. Each evaluation uses the traced
UV stations to initialize a new contact solve. It returns the center, its
parameter derivative, and both contacts with their face UV coordinates.
`EvaluateJet` differentiates the contact equations for the second derivative
when the source guide supplies its third derivative. Closed traces require the
center and both contacts to meet at the seam and the center tangent to agree.

The native fixture invokes `FilletSession::prepare_constant_radius_edges` and
`preview_fillet_surfaces` from `blend/fillet_executive/session.rs` on a straight
cuboid edge, a convex cylinder rim, a concave circular shoulder, and an elliptic
extrusion rim. It reads both preview boundaries as the rails and reconstructs
each circular section's center from three points. The TUnit replay checks three
sections per case. It aligns elliptic samples by projecting the native wall rail
onto the source edge and compares straight or circular sections in their common
cross-section coordinates. Independent tests cover radius and tangency, contact
UV lifts, an acute wedge, derivative checks, the closed seam, and rejection of
a same-face seam and collapsed offsets.

## Bounded support extension

The continuation reads a line or circular generator and the rotation from the
authored rational control net. It checks that the net separates into those two
directions by comparing the rotation of every meridian control and the
relative weights along each row. The original face coordinates and spline
spans are retained. The contact solver extends a chart when it is needed and
keeps adjacent continuation seeds on nearby periodic copies across a seam.

The bounded fixture compares cylinder, cone, trimmed sphere, and torus sectors
with the pinned `OffsetSurface` extension and `gn_solve_station_with`. Each
comparison measures the center and both contacts at three stations where the
curved contact lies past the authored angular boundary. TUnit repeats the
comparison after Record round trips and checks the first and second
derivatives by finite differences. Additional cases exercise a transposed,
reversed, and rescaled sphere or torus chart and reject an incompatible
rational weight net. These cases exercise the contact stage. The narrow
cylinder sector reaches a rail-trimming failure in the native fillet executive.

## Round faces from traced contacts

`RollingBallSpine3d.TryCreateCircularRoundSurface` constructs the exact circular
section envelope from the traced branch. U retains the source edge parameter
and V crosses from the first rail to the second. The construction prepares a
fixed spline support wherever a contact extends past the authored chart.
Planar supports can use an equivalent oriented affine chart. Spline charts
scale their coordinates for the interval station solver.

`TryCreateRoundSheet` retains the chosen interval and constructs its transverse
end trims over a certified spline form. For a circular guide on coaxial
supports, it sweeps the section on the guide's own rational basis and certifies
the resulting torus. A full convex or concave rim shares one seam edge between
its two UV sides. Other guides use the spline-form deviation certificate and
retain the procedural definition through Record exchange.

For a constant-radius round across a single support knot below C², the
certificate follows the two continued spline cells of `gn_enclose_over_using`.
Both contact solves use the same seed and Newton box. The fitted patch is
recertified against both section enclosures. A box touching multiple low-order
knot lines still needs subdivision or a broader cell-enumeration proof.

The Rust preview supplies three section midpoints on each of the box edge,
convex rim, concave rim, and elliptic rim. Eight more samples cover the
elliptic quarter-turn joins and the two approaches to its seam. TUnit checks
the exact section and the spline form, both incoming and outgoing tangents,
Record round trips, an indexed mesh with only the two rails open, and the
elliptic round area against Ops, the native inserted face, and the independent
perimeter integral. Separate checks cover the clipped box area, three clipped
intervals on the elliptic rim, and exchange of clipped rounds on extended
cylindrical and conical charts.

## Closed circular rounds on solids

`ExactRoundBuilder.TryInsertCircularRound` replaces one sharp circular edge
with its toroidal round. Planar rails project onto their original affine
charts. On a full-turn meridian chart, the operation clips the support at
the rail's constant meridian parameter and shortens the seam. The replacement
rails are shared between the round and its two incident faces. A new seam
separates the two UV sides of the round. The shell orientations determine
the new face's sense in both the material and boundary regions.

The fit checks keep the planar rail inside the face and use the control
hulls of the other trims to exclude intersections with them. The meridian
enclosure also checks clearance to unrelated faces, including faces in
other material components. Failed edits return no replacement snapshot.

The pinned `fillet_edges` fixture exercises the whole executive on a
cylinder, frustum, hollow cylinder inner rim, concave boss, spherical
shoulder, and clipped torus. The native hollow cylinder is made by
extruding an annulus. The concave boss uses a circular base in C# and a
box base in Rust. The replay compares changes in exterior area and volume,
inserted face area, and the face count. TUnit checks both rail lifts, face
tangency, Record and STEP exchange, and closure of the indexed mesh. For
the clipped torus, the native area change differs from direct meridian
integration by about `2.9e-5` square units. The test checks the managed
area against both references with their respective bounds. Additional
cases check thin retained faces and clearance to a separate solid.

## Closed spline rims on solids

`ExactRoundBuilder.TryInsertClosedRound` uses the toroidal path for a compatible
circular rim. It also inserts a spline round between an affine cap and a
perpendicular spline extrusion. It checks the extrusion's full control net,
clips the wall and shortens its seam on a constant parameter, and compares the
lifted wall isocurve with the shared round edge over every knot span. The
planar rail projects into the cap chart. Control-hull separation checks the
original trims, and a winding test preserves the nesting of any other cap
loops. The round's control net stays in the strip between the two rail planes.
Hull subdivision checks clearance against unrelated faces.

The pinned `fillet_edges` fixture passes level-two B-rep validation on the
elliptic extrusion and adds one face. TUnit compares the exterior area change,
volume change, and inserted face area. An independent normal-plane integral
checks the volume change. The replay checks shared rail lifts, tangency,
preservation of the procedural definition through Record, and a closed
oriented indexed mesh. A rigidly posed case exercises STEP exchange. Additional
cases check a short wall and an aperture with and without enough clearance.

## Open straight edges on planar solids

`ExactRoundBuilder.TryInsertOpenRound` replaces one straight edge of a
planar solid. At each endpoint, the third incident face must be a transverse
plane. The two side faces and the endpoint edges determine the signed radius.
The circular section is projected along the cylinder axis onto the two cap
planes. Projection preserves its rational weights. Linear interpolation
between the projected control rows represents the exact cylindrical patch
with both ends cut, including for inclined or nonparallel caps.

The controls verify positive separation between the two cuts. Each rail must
lie inside its original side trim and each arc must fit inside the triangle
formed by the split corner and its two contacts. The cap classifies that
triangle on the material side for a convex cut and on the open side for a
concave fill. The four new boundaries are shared with the original faces.
The operation keeps their charts and shortens their adjacent straight edges.

The pinned `open-edge-rounds` probe uses the prism construction from
`fork_b9d6a72_equal_area_wedges.rs` and invokes `fillet_edges` with circular
sections. Acute, obtuse, tilted and concave prisms pass level-two validation
and gain one face. TUnit compares the area and volume changes and the area of
the inserted face. It also checks the normal-plane integrals, same-parameter
lifts on each side of all four boundaries, rail tangency, and welded mesh
closure. The tilted case passes STEP exchange. An independent regression uses
nonparallel caps with closed-form area and volume, and another checks rejection
when a cut consumes the end of an edge.

`ExactRoundBuilder.TryInsertRebuiltOpenRound` takes a synchronized rail set from
`TryRebuildRoundRails` on the same planar host. The loft reaches beyond both
original end faces. Each cap intersects both rails and then cuts the skin, using
an exact isocurve where it lies on the cap or a traced section for an inclined
cut. Each retained rail is checked against its original side trim. The result
shares all four new edges between the round and the shortened faces. Either
direction of the authored rails and either order of the two supports are accepted.

The four pinned prism cases also exercise this entry point. TUnit compares the
measured solid with Rust, checks both lifts of the four edges, and verifies a
closed welded mesh after a Record round trip. A fifth case refuses a rebuilt
skin that ends before reaching a cap.

Other termination faces, general curved guides and support pairs, interacting
edge rounds and corner patches, other radius laws, and simultaneous
low-continuity support-knot crossings remain follow-up work.

## Cylindrical termination

`TryInsertOpenRound` also supports cylindrical end faces on a straight edge
with planar side faces. The end must admit a single crossing section across
the round, and its two neighboring edges must be isocurves in the retained
cap chart. The bounded spline intersection produces a spatial curve and
two parameter trims. Both lifts are recertified after matching the trim ends
to the retained isocurves. The new round keeps its exact cylindrical support
and a trimmed boundary with one shared spatial edge per end.

The pinned `curved-end-round` fixture replays
`fork_4a58f3d_round_ending_on_a_cylinder.rs` and a two-cylinder variant. Both
pass native level-two B-rep validation and add one face. TUnit compares
exterior area change, removed volume, inserted face area, and the number of
curved end edges. It checks both cap lifts, the independent normal-section
volume integral, the symmetric two-end volume, and refusal when the round
reaches the bottom face. The posed case exercises the default `1e-8` model
tolerance, STEP exchange, and corner normals.

The curved-end mesh regression also exercises a Tess repair. Two adjacent
charts can independently triangulate the same internal diagonal between
shared boundary nodes. Tess subdivides the conflicting interior sides
at separate points on their faces. The original boundary samples and the
mesh incidence of the shared B-rep edge are preserved.

## Tangent cylindrical termination

`TryInsertOpenRound` can cut a straight circular round where one planar
support runs tangent into the cylindrical cap. The two adjoining edges must
be isocurves of the same cap chart. Imported spline trims on those isocurves
are accepted. The search is bounded by the nearby isocurves, which selects
the intended branch even when the full cylinder also meets the round on the
opposite side. The branch stays inside that window apart from its two rail
contacts, clears the other cap trims, and is certified against both faces.
The cut can extend a reentrant portion of the cap when the old corner moves.

The pinned `fork_856b54e_tangent_end.rs` front round passes level-two
validation. The native probe exports its unrounded body as STEP and captures
17 samples along the cut, the change in face count, area, and volume. The
same input and a rigidly transformed copy pass the TUnit insertion test at
the default tolerance. The test verifies the two trim lifts, the sampled
locus, the measurements, Record exchange, welded mesh closure, and refusal
when the radius consumes a side edge. The native volume change is
approximately `-32.3064750439`.

For bounded analytic cylinder sections the intersection at internal tangency
has a double root. The half-angle factor retains a nonzero one-sided tangent
on each incident branch. A separate TUnit regression compares this locus with
the same native samples and checks the first derivative and both trim lift
bounds with shifted angular windows and exchanged supports.

## Concave circular round with tangent planar ends

`TryInsertOpenRound` also accepts an open concave circular edge between
orthogonal cylindrical and planar supports. Where the two ends lie on
tangent planes, the round uses an exact toroidal form. Each end rib advances
from the inner rail in the tube angle. A half-angle formula keeps its slope
finite at the tangent contact, and the composed spline is certified on the
torus and the original plane. The local stitch extends each cylindrical
generator, shortens each planar edge, and enlarges the two planar end charts
in their original UV coordinates. Aligned Bézier spans certify the new
cylindrical rail and the extended generators.

The same native STEP input now exercises the concave round and its rigidly
transformed copy. The pinned Rust result passes level-two validation and adds
one face with a volume gain of about `18.4553630693`. TUnit compares 17
samples per rib, verifies the tangent at the cylindrical rail, checks both
trims on all four new boundary curves after Record exchange, and verifies the
closed mesh. An independent section integral checks area and volume changes.
The native area delta differs from the integral by approximately `3.8e-6`,
so the area comparison allows `5e-6` against Rust and `3e-8` against the
integral.

## Chamfers with tangent ends

`TryInsertOpenChamfer` uses a common setback measured in the section normal
to the edge. Straight planar supports use a planar chamfer. For a cylindrical
end at a tangent seam, the cut is an exact rational conic obtained by
projecting the adjoining cylinder isocurve along the generators. This
retains its regular tangent at the end. For the orthogonal concave circular
edge, the chamfer is a cone. Its two tangent planar ends cut exact hyperbolic
arcs. Both cases reuse the open-edge stitch and certify the shared lifts in
the retained face charts.

The native straight and concave chamfers from `fork_856b54e_tangent_end.rs`
pass level-two validation. TUnit compares the three ribs, areas, and
volumes on the native STEP input and on a rigidly transformed copy. It
checks endpoint tangents, independent area and volume integrals, shared
trims after Record exchange, and the closed mesh. An acute planar prism
exercises the equal-setback convention away from a right angle.

The native fitted chamfer ribs differ from the exact sections by up to
`7.8e-6` for the straight edge and `2.7e-6` for the concave edge. The sample
comparisons allow `8e-6` and `3.2e-6` respectively. Both support equations
are independently checked within `1e-8`. The native area changes agree
within `5e-6`, and the independent area and volume integrals within `3e-8`.

## Drafted tangent termination

`TryInsertOpenRound` also accepts the drafted conical end of a straight
round when the cone axis is perpendicular to the edge and the adjacent
trims follow the cone's isocurves. A taper sweep can represent its flat
trapezoid faces in bilinear UV charts. The affected planar faces transfer
their spatial trim curves by affine projection before the local stitch.
The cone keeps its original chart.

The conical rib continues from the tangent rail using the squared chord
of the circular section to factor the cone intersection radicand. Its
signed branch follows the adjoining circular edge in the original chart.
The fit splits where it crosses a chart knot and encloses the lift
deviation on both supports. The tangent has finite nonzero speed at the
contact.

The pinned `drafted_front_round_r2` case in
`fork_9bebf34_tangent_end_cases.rs` passes level-two validation. The
native STEP input and a rigidly transformed copy exercise the 5-degree
draft in TUnit. The tests compare 17 native rib samples, verify both
surface equations and the endpoint tangent, and check the shared trims,
Record exchange, and mesh closure. Independent section integrals check
both measurements. The native volume change is approximately
`-25.8610269506`. Its area change differs from the independent integral
by about `1.88e-5`.

Other drafted end geometries remain open.

## Mixed corner surface reconstruction

`HomogeneousCoonsBoundary.FromHermiteRibbon` builds the transverse field of a
prepared side in four-dimensional homogeneous coordinates. A cubic coefficient
multiplies each of the position, tangent, and transverse direction. The caller
can supply the alternate tangent field used by SolidCore's shared conic. The
managed implementation forms the products on Bézier spans and checks that the
result joins across each break.

`BSplineSurface.CreateRationalCoonsPatch` combines the two Hermite surface
blends and subtracts the corner interpolant. It uses the U-running sides for
the corner positions, U partials, and mixed partials, and the V-running sides
for the V partials. The result is a positive-weight NURBS surface on the unit
square.

The pinned `rounds_together_r2` case in `fork_9bebf34_tangent_end_cases.rs`
produces two mixed corner surfaces on a level-two-valid native body. The probe
reads the prepared sides from both native corner definitions and captures the
resulting ribbons and surface jets. TUnit compares all eight ribbons at 33
sites each, and both surfaces at 81 sites each. The tests also check one-sided
jets at span breaks, coincidence with the common conic, and matching tangent
planes along it.

The shared conic can be reconstructed from the two trim jets at the rail
crossing, the common plane, and the tangent at the original vertex.
`TryCreateInflectionConic` selects the outgoing asymptotic direction for
rounds and the tangent bisector for chamfers. The TUnit round case uses the
two native trim jets and compares 17 conic positions and tangents. A separate
chamfer case verifies the bisector and the round's refusal without a positive
asymptotic direction.

### Mixed corner rail and trim construction

`MixedRoundCorner.TryLocateRails` identifies the common-plane and side
rails on the two round charts. The crossing seed selects the local solution
near the original edges. Each side rail is intersected with the normal
extrusion of the opposite common-plane rail by solving in projection and
clipping to the extrusion's finite reach. The intersections with the
tangent seam lie on opposite sides of the original vertex.

`TryCreateTrim` traces each round against the opposite rail's swept wall,
advancing across the round from one rail to the other. It anchors both UV
ends and produces a spatial spline plus both UV curves. The fit splits at
the chart knots it crosses and bounds the two lift residuals.

The native probe captures the two underlying round nets and the trim curves
stored in their corner definitions. The TUnit tests compare all five
constructed vertices, check the signed seam side, and compare 33 stations
per trim to the native result within its recorded `4e-5` corner tolerance.
The managed round and wall lifts are both certified at `1e-7`, with
independent circle and plane checks. Both cases also run after rigid
placement with the concave round's cross parameter reversed.

The verified trim path uses a trace that advances monotonically across the
round chart.

### Homogeneous trim boundary and cross derivative

The round trim path composes the fitted UV spline with both the round's
homogeneous position and its homogeneous V partial. It splits the UV spline
at chart crossings and composes each Bézier cell in its original weight scale.
The resulting fields preserve one-sided values at a genuine break. Rational
UV inputs contribute their denominator to each composed basis function.

The boundary drives a piecewise projective reparameterization. At each join
the least-squares solve uses the two homogeneous endpoint tangents and the
common position. The same map is applied to the UV curve and the transverse
field, which is first elevated to the boundary's degree in the round path.

The pinned probe compares all four homogeneous coefficients of the
composed position and cross-derivative values at 65 stations on each round.
It also compares the adjusted join and the reparameterized companions in a
rational two-span case. TUnit checks the quotient-rule cross derivative,
repeated chart crossings, the distinct limits of a partial at a chart break,
and that the adjusted managed trim and UV curve still trace the same boundary
on both rounds, including after rigid placement and chart reversal.

The boundary can be rescaled to unit weights at both endpoints by multiplying
by a positive scalar spline. The cubic factor also removes the endpoint
weight rates when its Bernstein controls are positive and the boundary
degree permits it. The affine factor supplies the endpoint weights in the
other cases. TUnit compares both factors to pinned Rust and verifies that
points and Cartesian tangents keep their parameterization.

### Coupled mixed round patches

The round-to-wall intersections now fit UV splines using the endpoint
derivatives from the intersection Jacobian. Position-only interpolation
reached the trim lift tolerance but left a larger residual in the coupled
twist equations. Using the endpoint derivatives keeps the corner solve
within the native residual gates.

The two corner patches share a direction field along the inflection
conic. The construction derives its planar component from the conic's
weighted tangent and distance to the wall. The other component points
along the seam. The four equations at the shared endpoints solve for one
positive seam rate. Each outer corner has its own twist solve. The managed
solver uses a truncated SVD with the native rank threshold and least-norm
solution.

TUnit compares the eight solved endpoint frames, seam rate, and both patch
jets against pinned Rust with prepared trims, and checks refusal for an
incompatible ribbon. The managed construction also starts from both
untrimmed round charts. It fits the two round trims, derives the side
directions from the wall geometry, and orients the completed patches.
In the original and rigidly moved cases, TUnit checks that the shared
conic agrees with the native curve within its recorded tolerance, and
that the two patches meet each other and their rounds with common tangent
planes. The moved case reverses the concave round's transverse chart.
### Mixed corner record and recertification

`MixedCornerDefinitionRecord` stores the two round charts, common plane,
four solved ribbons, aligned round trim, side indices and orientation.
`MixedCornerSurfaceRecord` carries the definition beside its modeled
spline. A B-rep face stores the same definition beside its existing form.

Convert rebuilds the Coons rule, checks its trim endpoints on the selected
round, and checks the conic controls in the common plane. The modeled form
is verified against the rule over the square's axis symmetries. The managed
certificate overlays the two knot grids and bounds their rational
difference on each Bézier cell. This also admits equivalent spline bases
whose deviation stays within the recorded tolerance. Evaluation keeps the
authored form's chart.

The pinned Rust probe rebuilds both original mixed surfaces from their
records and supplies refusal decisions for altered controls, an off-round
trim, a displaced common plane, and an invalid side index. TUnit compares
both restored charts' points and first partials, checks the regenerated rule,
and exercises JSON exchange, reversed and swapped form axes, and B-rep face
record exchange after rotation, translation, and uniform scale. The B-rep
test uses a sheet with one labeled face.

Exchange of these procedural definitions through STEP remains open.

### Mixed chamfer surface reconstruction

For a chamfer the four position curves define a G0 Coons patch. When two
adjacent sides lie on a wall, the correction from the opposite side is
weighted by the signed homogeneous wall height of the transverse curve.
This preserves the wall boundary and keeps the lower patch's control hull
on the material side. The ordinary bilinear weights apply when the two
sides do not lie on one wall.

The pinned Rust probe runs the distance-2 peg regression and captures both
procedural faces with their supports, trim charts, exact sides, and native
nets. TUnit rebuilds and exchanges both faces through JSON, compares all
four side lifts and the interior points and first partials, and checks that
the lower net has positive weights and stays above the original wall
within `1e-10` model units. The chamfer Record uses `IsChamfer` and allows
position-only sides.

- [Chamfer Coons patch](../../src/TedToolkit.Geometry/BSplineSurface.ChamferCoons.cs)
- [Mixed corner exchange regressions](../../tests/TedToolkit.Geometry.Tests/SurfaceConverterTests/MixedCornerRoundTripTests.cs)
- [Pinned Rust mixed corner probe](../../tests/Reference/SolidCore/src/mixed_corner.rs)

### Mixed chamfer insertion into a closed solid

`ExactRoundBuilder.TryInsertMixedChamfer` accepts two `BrepEdgeChamfer`
values. Each edge's offset places the rails using the same support contacts
as the corresponding round. The linear section between those rails gives
the straight planar and circular conical chamfer charts. The corner joins
their trims with a shared rational conic whose tangent at the rail crossing
bisects the two trim tangents in the common plane.

The planar cap intersects the straight chamfer along a line. On the conical
chamfer the plane height varies linearly along each ruling. The signed
heights of the two rails give a rational V trim on the shared angular basis.
The managed rib is the spline image of that trim, with its other parameter
curve projected into the cap plane. The insertion shares these ribs with
the cap loops and reuses the mixed junction's radial topology.

The pinned comparisons use offset 2 on both edges of the ordinary and
drafted pegs, and offsets 1.25 and 2 on the straight and circular edges of
the ordinary peg. TUnit compares the support charts, corner loops, and
sampled cap ribs in both original and relocated placements. After Record
exchange, each solid has four added faces, eleven
added edges, and seven added vertices. The indexed mesh is closed with
Euler characteristic two. The measured changes agree with Rust within
`5e-4` square units for area and `2.5e-4` cubic units for volume. Excluding
the corner patch areas, the area changes agree within `3.5e-5` square units.
The managed trim retains the integrated arc-length parameterization used
by the mixed round path.

- [Mixed blend insertion](../../src/TedToolkit.Geometry/ExactRoundBuilder.MixedRoundInsertion.cs)
- [Conical cap rib](../../src/TedToolkit.Geometry/SurfaceIntersections.ExtendedTangentConicalRib.cs)
- [Solid insertion regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.MixedChamfer.cs)

### Mixed corner boundary topology

The two reconstructed patches form one open B-rep shell. The corner
topology contains six vertices, two oriented loops and seven edges.
Both loops use the same rational inflection edge with opposing traversal.
The other six edges retain their round, wall or seam identity for later
attachment to the host body. The rail stations remain available for that
attachment.

The pinned Rust probe reads the actual corner face loops from the validated
`rounds_together_r2` solid. TUnit compares loop order, oriented endpoints
and shared edge identity in the original position and after a rigid move
with the concave round's transverse chart reversed. The Record round trip
preserves both mixed corner labels and each trim lifts to its spatial edge.
The tessellated shell has one connected boundary, with exactly one triangle
from each patch along every segment of the shared edge.

- [Corner topology](../../src/TedToolkit.Geometry/MixedRoundCorner.Topology.cs)
- [Topology regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/MixedRoundTopologyTests.cs)

### Mixed ring classification

The selected edges must meet at one vertex with opposite material
convexity and parallel end tangents. The classifier reads the shared planar
face and the two walls from the radial face uses. The straight seam must join
the walls tangentially. For a four-edge vertex the other wall is reached
through a straight, tangent continuation of the seam, with one intervening
face common to both unrounded edges.

The historical Rust probe takes the edge roles and support face IDs from its
fillet session, then reads their geometric signatures from the original
body. TUnit matches these against `rounds_together_r2` and the drafted
source from `issue_2368_together_r2_keeps_corner_reason`, including reversed
selection, a rigid move, and selections that cannot define a mixed ring.
For the straight and circular guides of the three-edge fixture, the
recognized host supplies the full support frame to both corner patches.

The current pin retains the same drafted SMB input, Git blob
`cc5dd3a2dfc8a843618bf842cde838236d96015a`. The [pinned native regression](../../externals/solidcraft/solidcore/crates/solidcore/tests/issue_2368_together_r2_keeps_corner_reason.rs)
passed in a [Release replay](../../.reference/current-pin-baseline/2368-native-refusal.retry.release.log).
For the two selected edges rounded together at radius 2, it asserts
`CornerUnsupported` with reason `MIXED_ROUNDS_NOT_BUILT` at
`(40, 0.87488663525924, 10)` within `1e-6` for the first-pass fillet session.

The [current Rust public Ops snapshot](../../tests/Reference/mixed_round_rollover.solidcore.json)
uses that same SMB, radius 2, and exact picks. `blend` on the SMB and
`blend_ordered` on its portable record succeed in both selection orders. All
four results pass the native Full check with 10 faces, 22 edges, and 14
vertices. Volume is `8277.10432266928` to the reported precision, measured at
relative tolerance `1e-10`. The convex-first Cusp Roll-over retry handles the
first-pass refusal. The [frozen managed public replay](../../.reference/current-pin-baseline/2368-managed-output.json)
refuses the same selection, although the [managed ring classifier](../../.reference/current-pin-baseline/2368-classification.raw.log)
identifies the shared corner on the raw and converted bodies. Public C#
parity requires the two-pass construction on the draft. The STEP ring test
continues to cover classification.

The [managed construction probe](../../.reference/current-pin-baseline/managed-2368-rollover-stages/stages.raw.json)
permitted cleanup of the one and two candidate seam edges separately while
keeping the other edge identities. The cleanup retained the original
8-face solid in both trials, and `TryInsertOpenRound` refused the original
convex guide both before and after cleanup. The first managed construction
step remains unverified on this archived body.

Regenerate the snapshot with `dotnet run --project build/Geometry.Reference -c Release -- current --fixture mixed-round-rollover --output tests/Reference/mixed_round_rollover.solidcore.json`.

To reproduce the drafted source STEP, set
`TEDTOOLKIT_MIXED_DRAFTED_STEP_OUTPUT` to its output path when running
`dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture mixed-corner`. The probe exports the original
body supplied by the regression, before rounding.

- [Ring classification](../../src/TedToolkit.Geometry/ExactRoundBuilder.MixedRoundRing.cs)
- [Ring regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.MixedRing.cs)
- [Drafted source STEP](../../tests/Reference/Step/drafted-mixed-source.stp)

### Mixed round preparation from a solid

The original face sectors select the solid side for the radius offsets.
The planar pair makes the convex cylindrical round. A common plane and
a coaxial cylinder or cone make the concave toroidal round. Both untrimmed
charts extend past the original edge limits so the corner intersections
can be solved. The straight extension uses half the sharp edge length at
either end. The open orbit extends by one quarter of the missing turn at
either end when its original sweep is below 350 degrees.
When both sides of the extended orbit cross the linear rail, the crossing
seed lies on the selected convex guide's side of the original vertex.

The imported circular guide and analytic wall can differ by numerical
roundoff in their axes. The solver moves the analytic wall onto the common
axis only when the translation and angular displacement over the original
control hull fit its distance budget. Both round charts, both corner
patches, and the oriented corner loops are computed from the original
B-rep and the selected radii, in managed code.

The pinned Rust samples cover the ordinary and drafted source solids at
radius 2 and the ordinary solid at radii 0.125 and 0.25. The smaller
radii exercise both extended-rail crossing candidates and radius assignment
when the concave edge comes first. TUnit compares round points and tangent
planes on the common chart extent and checks the endpoints of the two
rails of each circular chart and the ordinary straight charts. The drafted straight chart uses the
sharp guide endpoints for its extensions, so its outermost stations differ
from the native solver's adjusted stations. TUnit also compares the oriented
corner boundaries after Record exchange and checks the tangent joins to
both generated rounds. This result supplies the charts used for the cap
cuts and the boundary geometry inserted into the host.

- [Mixed round preparation](../../src/TedToolkit.Geometry/ExactRoundBuilder.MixedRoundPreparation.cs)
- [Preparation regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.MixedPreparation.cs)

### Trimmed mixed round shell

The original vertex at the far end of each guide identifies its cap and
the boundary edges that carry the new contacts. The straight round's
cap is the exact projection of its section along the ruling direction.
On the concave round, a half-angle form of the tangent plane equation
locates the section throughout the tube arc, including the drafted wall.
The fitter splits the section at the angular knots and certifies its
spatial and plane lifts. The drafted cap reaches the upper wall through
the continuation of the original seam.

Two trimmed round faces join the two corner patches along existing
topological edges. Their rail isocurves stop at the actual far caps and
the existing corner trim endpoints. The resulting open shell has four
faces and three internal shared edges. Its cap trims and original cap
indices are available for editing the host body.

The pinned Rust probe follows the mixed trim on each corner patch to
the round that uses it and samples that round's far rib. TUnit compares
the boundaries and the spatial rib samples after Record exchange, checks
the UV lifts and opposing traversal at the joins, and tessellates the
open shell as one indexed disk. Coverage includes the two pegs at radius
2 and the unequal-radius ordinary case, each at two placements.

- [Mixed round trimming](../../src/TedToolkit.Geometry/ExactRoundBuilder.MixedRoundTrimming.cs)
- [Extended tangent end fitter](../../src/TedToolkit.Geometry/SurfaceIntersections.ExtendedTangentToroidalRib.cs)
- [Trimming regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.MixedPreparation.cs)

### Mixed round insertion into a closed solid

`ExactRoundBuilder.TryInsertMixedRound` accepts two edge and radius pairs.
The selected straight and circular edges share a planar face. The
straight edge has a planar wall, and the circular edge has a coaxial
cylindrical or conical wall. Both far ends terminate on planar caps.

The two sharp edges are replaced in the common and wall loops by the
new rails and corner edges. The distant caps retain their other edges
and receive the new ribs. At the four-edge vertex, the short seam
between the original wall sectors becomes part of the boundary of
their intervening face. The two region shells use each edge twice in
opposite directions. The new snapshot retains the geometry and attributes
of surviving entities.

The pinned Rust regressions add four faces, eleven edges, and seven
vertices across the ordinary and drafted pegs at radius 2, the unequal
pair at radii 0.125 and 0.25, and the ordinary peg at radius 5.
TUnit checks those changes after Record
exchange, matching edge and trim parameter limits, the material census,
and a closed mesh of Euler characteristic two. The tests also refuse a
repeated selection and a radius that consumes the available end.

The managed trim uses integrated arc length to parameterize its path.
SolidCore's marched trim uses cumulative chord lengths. The two choices
produce slightly different Coons interiors. For the tested ordinary
and drafted cases at radius 2, the total area and volume changes agree
within `5e-4` square units and `2.5e-4` cubic units. The unequal-radius
case agrees within `1e-5` for both. At radius 5 the verified bounds are
`2.1e-3` square units and `1e-3` cubic units. The radius-5 test also
checks the trim endpoints, supporting charts, tangent planes, and the
rounded faces against the native trace after it reaches the extended seam.
After removing the two corner patch areas, the change in the remaining
face areas agrees within `2e-5` square units for every case. Matching the
marched parameterization and extending insertion to other support
configurations remain open.

- [Closed solid insertion](../../src/TedToolkit.Geometry/ExactRoundBuilder.MixedRoundInsertion.cs)
- [Insertion regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.MixedInsertion.cs)

- [C# entry point](../../src/TedToolkit.Geometry/Brep.RollingBallSpine.cs)
- [TUnit regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.cs)
- [Bounded support regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/BoundedRoundSpineTests.cs)
- [Round face construction](../../src/TedToolkit.Geometry/RollingBallSpine3d.RoundSheet.cs)
- [Round face regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.RoundSheet.cs)
- [Solid insertion regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.RingInsertion.cs)
- [Native probe](../../tests/Reference/SolidCore/src/rolling_ball_spines.rs)
- [Native solid insertion probe](../../tests/Reference/SolidCore/src/ring_insertion.rs)
- [Native open-edge insertion probe](../../tests/Reference/SolidCore/src/open_edge_rounds.rs)
- [Open-edge insertion regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.OpenInsertion.cs)
- [Native cylindrical termination probe](../../tests/Reference/SolidCore/src/curved_end_round.rs)
- [Cylindrical termination regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.CurvedEnd.cs)
- [Tangent termination probe](../../tests/Reference/SolidCore/src/tangent_end_round.rs)
- [Tangent termination regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.TangentEnd.cs)
- [Analytic cylinder section regression](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionsTests/IntersectCylindersTests.cs)
- [Analytic torus section regression](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionCurve3dTests/TorusPlaneIntersectionTests.cs)
- [Tangent chamfer regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.TangentChamfer.cs)
- [Drafted tangent probe](../../tests/Reference/SolidCore/src/drafted_tangent_round.rs)
- [Drafted tangent regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/RollingBallSpineTests.DraftedTangent.cs)
- [Homogeneous Coons construction](../../src/TedToolkit.Geometry/BSplineSurface.RationalCoons.cs)
- [Mixed corner conic construction](../../src/TedToolkit.Geometry/MixedRoundCorner.Conic.cs)
- [Mixed corner rail placement](../../src/TedToolkit.Geometry/MixedRoundCorner.Rails.cs)
- [Mixed corner trim tracing](../../src/TedToolkit.Geometry/MixedRoundCorner.Trims.cs)
- [Homogeneous trim composition](../../src/TedToolkit.Geometry/BSplineSurface.HomogeneousTrim.cs)
- [Projective continuity adjustment](../../src/TedToolkit.Geometry/HomogeneousBSplineCurve.AlignContinuity.cs)
- [Endpoint weight normalization](../../src/TedToolkit.Geometry/HomogeneousBSplineCurve.EndpointWeights.cs)
- [Coupled ribbon solve](../../src/TedToolkit.Geometry/MixedRoundCorner.Ribbons.cs)
- [Round patch construction](../../src/TedToolkit.Geometry/MixedRoundCorner.Patches.cs)
- [Mixed corner surface probe](../../tests/Reference/SolidCore/src/mixed_corner.rs)
- [Mixed corner surface regression](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/RationalCoonsTests.cs)
