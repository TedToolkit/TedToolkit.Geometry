# Bounded surface intersections

## Sphere and plane

`SurfaceIntersections.IntersectSpherePlane` intersects a sphere's
longitude and latitude rectangle with an affine plane rectangle. A
nonempty section is returned as rational spline arcs or isolated
contacts. Each arc carries a parameter curve on the returned rational
sphere chart and one in the input plane's coordinates. The three
curves share a parameter interval. The sphere's chart seam is placed
at the input's minimum longitude.

The builder intersects the exact section circle with the longitude,
latitude, and affine rectangle boundaries. It joins the accepted
angular intervals across the circle's original start. A chart seam
crossing or a pole ends a piece. A circle that crosses no chart cut
and stays inside both rectangles is returned once as a closed arc.

On the sphere, the method fits a cubic UV curve inside each rational
quarter patch. It composes that polynomial with the sphere patch and
clears the two positive denominators of the resulting lift and the
spatial arc. Rounded Bernstein coefficients enclose the numerator
residual over the full span. The fit subdivides until the bound meets
the tolerance. On the plane, the rational arc's control points project
directly into the affine chart. The lift bound is carried by each
returned arc.

The `surface-sections` fixture replays SolidCore's five sphere and plane
cases in `surface/surface/exact_pieces.rs`. TUnit checks piece counts,
crossing positions, coverage of native spatial samples, independent
arc length, both parameter rectangles, and the lift bound. Additional
cases exercise a shifted seam, skew affine axes, poles, simultaneous
clipping on both supports, and isolated contacts.

## Two spheres

`SurfaceIntersections.IntersectSpheres` uses the radical plane of the
two spheres to construct their section circle. Both spherical charts
contribute longitude, latitude, and pole cuts. Their spline patch
boundaries also determine where the shared spatial spline is
subdivided. At each subdivision both UV lifts must fit the tolerance.
Both returned charts preserve the caller's chosen seam.

The section radius uses factored gaps to internal and external
tangency. Following WR-79, the sphere-pair and sphere-plane solvers
retain small crossing circles whenever their radii exceed the
model-space tolerance. Smaller sections and near tangencies are
returned as contacts. A coincident sphere-pair result identifies the
supporting spheres. Analysis of coincident chart overlap remains open.

The same native fixture compares aligned and shifted seams, differently
oriented sphere axes, and a clipped window. It also replays the four
small radii on both analytic branches from `issue_396_small_loops.rs`.
TUnit verifies both UV lifts, the implicit sphere equations, arc
length, shared seam endpoints, internal and external tangencies,
separate supports, and simultaneous clipping against both charts.

## Coaxial sphere and cylinder or cone

`SurfaceIntersections.IntersectSphereCylinder` and `IntersectSphereCone`
intersect a bounded sphere with a cylinder or a single nappe of a cone.
The analytic circular branch applies when the sphere center lies on the
axis within roundoff. Each support uses the supplied angular minimum as
its chart origin. The radial chart's V coordinate is axial height.

Intersecting the generator with the sphere's meridian circle gives up to
two section heights. A root within tolerance beyond an axial end can be
clamped to the end if the clamped section still meets the tolerance.
A collapsed cone section gives a point. Angular clipping uses the sphere
and cylinder or cone rectangles and splits arcs at the chart seams and
sphere poles. Each spatial arc is extracted as a rational isocurve of the
cylinder or cone spline. Its UV curve in that chart is a straight line.
The sphere's UV curve shares that parameter interval and carries the
certified spherical lift error bound.

The pinned Rust fixture covers a cylinder and a frustum with two sections,
a shortened frustum with one section, and WR-704's cone with an apex
contact and a second circular crossing. The WR-704 fixture observes the
analytic result before UV clipping. TUnit compares classifications, arc
lengths, and the spatial samples, then verifies both lifts. Managed cases
also cover two simultaneous angular clips, a sphere pole, a rotated chart
seam, and a tangent circle on a narrowing cone.

## Off-axis sphere and cylinder or cone

The same entry points handle an offset sphere center. Each cylinder or
cone generator intersects the sphere at up to two heights. The angle
of that generator parameterizes the two branches. A small offset can
resolve a coaxial tangency into a crossing loop, so an offset beyond
roundoff uses the off-axis branch even when it is within model tolerance.

The radial height bounds and the sphere's latitude and longitude
boundaries give the trim events. Section pieces can end at a chart
seam, a sphere pole, a cone apex, or a square-root turn where the two
generator heights meet. Pole endpoints use the longitude approached
from within the piece. A shared cone apex is returned once as a point
when no arc reaches it.

Both trims are cubic splines on one parameter interval. Composing the
radial trim with the rational radial patch gives the spatial spline.
`SphereLiftDeviationBound` and `RadialLiftDeviationBound` expose the
enclosures of both chart lifts, computed from rounded Bernstein
residuals. The analytic coaxial branch retains its exact radial isocurves.

Nine pinned Rust cases cover one and two loops, internal and external
separation, external tangency, clipping, both cone slopes, and a common
apex. The C# branch partitions follow its own chart cuts, so TUnit
compares spatial coverage and the number of connected components.
Independent generator roots check coverage, and separate regressions
verify spherical windows, pole longitudes, a common isolated apex, and
the loop created by a small axis offset.

## Cylinder and plane

`SurfaceIntersections.IntersectCylinderPlane` intersects a cylindrical
rectangle with an affine plane rectangle. The result uses the
cylinder's minimum input angle as the seam of its rational chart.
The spatial curve and both UV curves share one parameter interval.

For an oblique cut, the plane equation gives axial height as an affine
function of the radial coordinates. Applying it to the quadratic rational
circle constructs the spatial ellipse. The circle parameter is also the
cylinder's spline U. Combining that affine parameter with the rational
height produces a cubic rational UV curve with the same denominator after
degree elevation. Transverse cuts use constant height. Parallel cuts use
one or two generators at constant longitude. Tangent generators are
marked in the result. A nearly parallel cut can use generators when the
axial drift fits within the model tolerance.

The cylindrical seam and both rectangles divide the section into
bounded pieces. Isolated rectangle contacts are returned as points.
The plane trim projects the spatial controls using the plane's original
scale and skew. The control residuals bound its lift across the entire
piece, including any near tangency.

The pinned Rust comparison covers a transverse circle, an oblique
ellipse, a height-clipped ellipse, two parallel generators, a tangent
generator, and an empty cut. The two oblique cases and the tangent case
use the analytic spatial output because the pinned exact UV clip
rejects them. TUnit checks spatial endpoints and sample coverage,
measures both lifts independently, and replays the 0°, 15°, 30°, and
45° cylinder tilt angles from WR-680 at the surface level.

Face-pair discovery also handles a labeled cylindrical B-rep intersected
by an affine plane. It reads the circular isocurve in the existing spline
chart and checks that the paired control rows translate along the cylinder
axis. The ruled section therefore uses the existing angular parameter,
including charts with swapped or reversed axes. The spatial conic and
both UV trims are clipped on that parameter.

The pinned analytic result supplies the circle or ellipse class, center,
and radii. TUnit compares these values and the native spatial samples,
checks both lifts, rejects a displaced control ring, and runs a clipped
ellipse through both imprinted sheets and a Record round trip.

## Cone and plane

`SurfaceIntersections.IntersectConePlane` intersects one bounded conical
nappe with an affine plane rectangle. It returns circles, ellipses,
parabolic and hyperbolic arcs, generators, and isolated apex or rectangle
contacts. The result's rational cone chart starts at the supplied
minimum angle. Its V coordinate retains axial height.

In each radial direction, solving the plane equation on the cone's
generator gives the height and radius with a common affine denominator
in the circle coordinates. Substituting the rational quadratic ring
produces the spatial conic. Zeros of the denominator, the cone seam,
and intersections with both rectangles separate the bounded pieces.
An accepted quarter can be subdivided to keep the rational weights
positive. The cone trim shares the ring's U and uses rational height
for V. Projecting the conic into the input plane gives the second UV
curve and encloses its lift error.

When the plane contains the apex, a zero of the generator's denominator
gives a whole generator, clipped to both rectangles. A tangent generator
uses SolidCore's model-distance test at both cone ends. A shared apex
appears as a generator endpoint if covered and as one point if isolated.

The pinned fixture compares eight cases from the analytic and general
intersectors, including two parabolic branches and two hyperbolic
branches. For those open conics the Rust implementation supplies spatial
samples at the general intersector's tolerance. Managed tests verify
the implicit cone equation, both lifts, the rectangles, seam endpoints,
reversed cone slope, and the separation of near-tangent generators.

## Circular torus and plane sections

`SurfaceIntersections.IntersectTorusPlane` returns exact circles and
arcs for planes normal to the torus axis or containing it. The
`TorusSurface3d` overload accepts a ring torus. The `TorusFaceLabel`
overload also accepts horn and spindle tori. Both angular seams of the
returned rational chart start at the supplied lower bounds.

A transverse plane solves the tube circle at its section height.
It preserves both latitudes when the plane crosses the tube and
marks the latitude of a tangent plane. A signed negative radius
uses the spindle's original sweep parameterization. A collapsed
latitude yields an isolated point with the correct tube parameter.
A plane containing the axis selects two opposite meridians and
preserves their circular shape. Supporting planes outside the
whole torus can give an isolated contact within tolerance or an
empty intersection.

The selected circle is clipped to its angular interval and to the
affine plane rectangle. The spatial spline is the corresponding
torus isocurve. Its torus UV curve is a straight parameter line
and its plane UV curve uses the same rational weights. Control
residuals enclose the error when lifting the plane UV curve.

The pinned fixture compares eight circular or empty cases,
including an equatorial horn contact, a signed spindle latitude,
and a quadrant window. The equator, horn, and spindle cases use
the analytic spatial output before the native exact UV clip.
TUnit also verifies shifted sweep and tube seams, phased and
rotated charts, and the spindle's axial pole.

## General torus and plane sections

The same API handles oblique planes and planes parallel to the
axis with an offset. At each sweep angle the plane equation has
up to two tube-angle solutions. Sweep turns follow the zeros of
their quadratic discriminant. The clipper also finds crossings
with the tube bounds and the roots of the implicit torus quartic
along each plane boundary. It retains the signed radial
coordinate on spindle tori. The sweep and tube seams, sweep
turns, and outside intervals can end pieces.

Each retained branch is fitted in the torus spline chart with
cubic UV spans. Composing each span with its rational torus
patch gives a shared spatial spline of degree 12. Rounded
Bernstein coefficients enclose conversion error in the torus
lift. The plane trim uses the spatial weights and lies in the
plane rectangle. Its control residuals bound the plane lift.
Both enclosures are returned on each piece.

The pinned reference compares ordinary oblique and steep cuts,
an offset axial cut, a clipped plane window, a Villarceau cut
and a spindle cut near its pole. The results are compared by
spatial samples and geometric connectivity because the managed
solver also separates pieces at sweep turns. At a Villarceau
crossing the shared points are on the returned pieces. Managed
tests check the two circles independently and verify a rotated
plane boundary with a repeated quartic root, an isolated horn
pole, and a clipped oblique branch on a phased chart.

## Sphere and torus sections

`SurfaceIntersections.IntersectSphereTorus` intersects bounded sphere
and torus charts. The torus overload takes a ring torus. The face-label
overload also accepts horn and spindle tori, retaining signed radii
on the spindle's inner sheet.

With a coaxial sphere, a planar circle intersection gives up to two
exact latitude sections. When the generator axes are parallel within
the native angle threshold, the sphere contributes its pole-to-pole
meridian in the positive radial half of the aligned generator plane.
The circle candidates are visited in native order. For the recorded
coaxial spindle, both candidates have negative radius, so neither
meets that sphere meridian. Half-angle factors distinguish a tangent
circle from two close circles. A sphere can also contain an exact
meridian circle. The solver retains that circle as an isocurve. A
shared torus pole becomes a contact when no curve reaches it.

For general offsets, each sweep plane cuts the sphere in a circle and
gives up to two tube angles. The discriminant is quadratic in the
projected separation of the circle centers. Solving in those coordinates
preserves short sweep intervals near a common meridian. The torus tube
limits and the sphere's latitude and longitude circles furnish clipping
events. Chart seams, poles, and sweep turns can split the result.

Cubic UV spans on the two charts share a parameter interval. For a traced
section the composed torus lift supplies the spatial spline. Adjacent
spans use their common closed chart edge at a knot. Rounded Bernstein
residuals enclose both UV lifts.

The [fixed coaxial observations](../../tests/Reference/sphere_torus_coaxial_generators.solidcore.json)
cover both latitudes in generator order, tangency, a gap, and the empty
spindle case. TUnit also checks the spatial components, independent
sweep roots, exact meridians, offset loops, partial torus windows, the two
limiting sphere longitudes at a pole, and a short sweep near meridian
tangency.

## Torus and cylinder or cone

`SurfaceIntersections.IntersectTorusCylinder` and `IntersectTorusCone`
accept bounded ring tori, with face-label overloads for horn and spindle
tori. They return paired UV curves and contacts, with the torus chart
first. Both surfaces keep their input angular windows.

Coaxial surfaces reduce to a meridian circle intersecting a line. The
bounded latitudes are exact rational circles and a repeated root can
give a tangent circle. Signed radii preserve the spindle's inner
latitudes. A parallel offset cylinder uses the intersections of its
transverse circle with the torus sweep ray. The factored radius
differences retain a loop near coaxial tangency. A supporting contact
at the outer radius or at the hole gives one point.

For other axes, the radial implicit equation cuts the torus meridian
in up to four tube angles. A binary quartic discriminant locates the
sweeps where roots meet. Latitude circles and radial generators
give the domain and patch boundary events. Between events, cubic UV
spans are fitted inside their respective rational patches. The composed
torus lift supplies the spatial spline, and rounded Bernstein bounds
enclose the deviation of both lifts on each span.

A meridian common to both surfaces is retained as an exact circle.
Canceling its vanishing angular factor preserves the remaining branches
as they approach the common circle. Chart seams and patch boundaries
can split the output. Pole contacts belong to the isolated-point
result when no retained branch reaches them.

Nine pinned Rust cases cover coaxial cylinders and cones, tangency,
parallel offsets, skew axes, and bounded windows. The native spindle
fixture observes the positive-radius latitudes. TUnit also checks the
two negative-radius latitudes analytically, independent sweep roots,
reversed charts, common meridians, the horn pole, and near-tangent loops.

## Coaxial torus pairs

`SurfaceIntersections.IntersectCoaxialTori` accepts ring, horn, and
spindle tori with a common axis. The axes may point in opposite
directions and each angular chart may have its own seam and tube phase.
The meridian-circle crossings generate exact rational latitudes.
A reflected meridian gives the additional intersections across signed
radius sheets. A collapsed latitude remains an isolated pole where
it lies outside the other intersection pieces.

On a common support, the overlap is the product of the clipped
sweep and tube intervals. The result includes the overlap rectangles
and actual trim boundaries. The UV curves use a rational linear change
of parameter across the conic spans. Rounded Bernstein residuals bound
the deviation when either UV curve is lifted back to space.

Seven pinned Rust scenes cover crossing and tangent latitudes, disjoint
and contained profiles, and two angular trim windows. TUnit also checks
reversed coincident charts, seam handling, shared edges and corners,
close crossings, opposite signed-radius sheets, and singular poles.

## Parallel offset torus pairs

`SurfaceIntersections.IntersectParallelTori` also accepts separated parallel
and antiparallel axes. At a fixed height, the two signed radial profiles
give up to two latitude circles on each surface. The transverse circle
crossings give the spatial sections. Eliminating the two radial square
roots gives equations of degree at most four for transverse tangencies,
angular trims, and chart seams. Tube extrema and poles furnish the other
height cuts.

Near a transverse turn the solver refines the height relative to the
cut and uses the same point on both joining branches. A shared meridian
stays an exact rational circle. Outside and bore contacts on the support
envelopes are emitted as isolated points. Other sections use certified
splines with paired UV curves.

Two pinned Rust scenes cover equal and displaced height profiles.
The equal-height Rust scene reports additional touching points on its
section curves. The managed point result represents isolated contacts.
TUnit also checks connected components, independent clipped slice
crossings, the exact common meridian, and near-tangent loops and joins.

## Nonparallel torus pairs

`SurfaceIntersections.IntersectTori` is the common entry point for bounded
torus pairs. It selects the aligned solver for parallel axes. On equal
centered tori the difference of the two implicit equations factors into
the axis bisector planes. Reflecting in each plane maps its section between
the two angular charts. The curves are split at their shared vertices
along the intersection of the planes.

On other placements the implicit equation of the second torus restricts
to a binary quartic on each circular meridian of the first. Its
discriminant locates changes in the number of tube roots. Circular
sections at trim limits and conic knots split the two rational charts.
Exact common meridians and shared poles are factored out before
tracking the remaining branches. Their joins, signed-radius sheets,
and the separate isolated contacts are retained. Each fitted curve
has a shared parameter interval and a certified bound for both lifts.

Eight pinned Rust scenes cover unequal and equal centered tori, skew
offsets, angular clips, and a gap. Touching points on the native centered
sections are checked as spatial witnesses on the managed curves. TUnit
also checks both signed sheets of a spindle, horn poles and their joins,
common circles, and the transition from an isolated outer or bore contact
to a small loop.

## Spline surface and plane

`SurfaceIntersections.IntersectSplinePlane` sections a bounded positive-weight
rational or polynomial tensor-product spline. It returns section curves with
the original surface UV and affine plane UV, isolated contacts, and the UV
knot cells coincident with the plane. The boundary curves of coincident
regions are clipped to both rectangles.

The solver extracts the active knot cells as rational Bézier patches.
Positive weights reduce the section equation to the sign of one
Bernstein control net. Sign-definite regions can be excluded.
Where the height numerator is monotone in one parameter, roots on
the two opposite edges delimit a single-valued branch. Subdivision
exposes branches of loops wholly inside the surface domain.
Separable fields and repeated quadratic roots retain zero-level
saddle crossings and tangential traces. Critical cells can give
isolated contacts.

A quadratic saddle with a zero stationary value factors into two
intersecting lines in the source chart. The solver reconstructs the
product and checks every Bernstein coefficient with outward rounding
before clipping the lines to the active cell. Splitting the lines at their
intersection preserves the four incident branches. An offset that
separates the crossing into a hyperbola keeps its two disconnected traces.

For higher-degree repeated sections, the solver can recover a signed
square with an optional constant offset from the height numerator.
It verifies the reconstructed Bernstein coefficients within roundoff
and excludes singular points of the factor in a band around each
retained level. A zero offset traces the regular zero set once.
Offsets on opposite sides of zero can separate the surfaces or give
two distinct crossing levels. The spatial and UV lifts are built from
the original patch.

Branches are joined through compatible UV and spatial endpoints.
Each fitted cubic UV span stays in its source knot cell. The spatial
spline comes from composing that span with the rational patch.
Outward interval arithmetic encloses the extraction and composition
with the source surface, and the residual of the affine lift from
the plane trim is bounded separately. Curve-plane root queries in
the plane chart clip the assembled trace to the plane rectangle.

The pinned Rust fixture compares two saddle branches, a closed
interior loop, a clipped half-loop, an isolated tangent point,
a rational patch, a coplanar rectangle, and
`tests/wr75_ssi_tangent_curves.rs::wr75_quartic_touching_a_plane_along_a_circle`.
The WR-75 regression verifies a single closed unit circle covering all
36 sectors of the native case and checks arc length independently.
A rational variant checks the quadrant selected by the affine plane
window. TUnit checks native
spatial coverage, analytic lengths and both lifts. The managed
boundary of a coplanar region can join Rust's individual edges
into a loop. Additional cases cover off-center and diagonal
tangency, a tangent break at a knot, and plane windows partly or
wholly inside a coincident patch.

## Two spline surfaces

`SurfaceIntersections.IntersectSplines` returns bounded sections in
model space, paired curves in the original UV coordinates, isolated
contacts, tangent junctions, and coincident UV cells. The
`Junctions` collection records one original UV witness on each
surface at a meeting of crossing branches. Each UV curve has a
certified model-space deviation bound from its spatial section.

When an injective planar projection is shared, the two control nets are
aligned in a common parameter rectangle. A scalar spline represents
their signed separation. Its zero set gives crossing and repeated
sections, isolated critical points, and common cells. An affine
correspondence handles different footprints, axis reversals, and
parameter ranges. Geometric progressions in a rational Bézier weight
grid permit a fractional-linear change on each axis. The solver maps
the computed trims back to the original rational coordinates.
Branch junctions split the section curves.

With different nonlinear projections, a common rectangle can also be
formed when both projected coordinates separate into strictly monotone
functions of their respective parameters. The weight grid of a rational
chart must factor into one positive vector per axis. Collocation proposes
polynomial height fields through degree four per axis. Composed Bernstein
coefficients enclose the reconstruction error in every source knot cell,
including the error in the factored weights. The reconstructed height
fields are accepted within a roundoff bound tied to the model scale and
requested tolerance. The trace is clipped in the common projection and
split at projected source knots for lift certification. Inversion returns
both UV curves and overlap cells in the original charts.

For surfaces swept affinely along nonparallel rulings, the control
net identifies a cross-section profile and a fixed vector on each
side. Projection normal to the two rulings reduces the intersection
to equal heights on the profiles. Profile knots and stationary values
split the inversion into monotone intervals. A dual basis recovers
the two axial coordinates. Intersections of projected profile curves
give the cuts at both axial windows and their source knots. The
solver retains ordinary degree-two joins and splits crossing branches
at shared tangent junctions, including junctions on a periodic seam.

For parallel rulings, the solver intersects the two profiles after
projection onto a plane perpendicular to the common axis. A profile
contact yields a generator or an isolated endpoint according to the
intersection of the two signed axial intervals. Original axial knots
split the fit internally and the result keeps a single generator.
The normals on the original supports determine crossing or tangency.

Projected coincidence yields common UV cells when the two profile
traces have a verified constant axial displacement. The proof aligns
the degrees and knots of the restricted control nets and checks
proportional weights. A geometric progression in the weight ratios
also verifies a fractional-linear correspondence on a Bézier span.
Both axial ends and the exposed profile ends give the boundaries.
Internal edges between cells and longitudinal seams of smooth closed
bands are removed. An axial interval that collapses to a single
station yields a shared tangent profile curve.

For coaxial surfaces of revolution with nonnegative meridian radii,
the solver recovers an angular curve and a meridian from the rational
control net. It verifies the weight factorization, the rotational
control net, and the unit-circle Bernstein coefficients. Meridian
intersections give the radii and axial stations of the sections.
Monotone angular spans match different phases, traversal directions,
and trim windows. The same correspondence lifts the spatial arcs
into both original charts. Coincident meridians yield paired UV
cells, and the boundary assembly suppresses interior seams and
collapsed polar edges. A common pole can survive disjoint angular
windows.

A spline whose active control net has an affine planar map can use
the spline-plane section solver. The affine plane is expressed in its
normalized chart for clipping. The result is then split at original
spline knots and fitted with certified lifts into both input charts.
This route handles a rational torus and a bilinear plane as two spline
inputs.

For other transverse sections, the search extracts Bézier cells and
excludes disjoint control hulls. An interval bound on a preconditioned
Jacobian certifies uniqueness in each slice of a regular cell.
Curve–surface intersections on the cell edges provide endpoints.
Subdivision supplies edges even for a loop wholly inside both input
rectangles. A local corrector continues each branch between its endpoints,
and Bernstein composition encloses both UV lifts. Ordinary cell joins
are assembled into connected curves or closed loops.

Fifty-two pinned Rust observations cover crossing and clipped curves, interior
loops, point and line tangency, saddle junctions, disjoint supports,
reversed and fractional-linear overlap, and crossed rational patches.
Six of these use nonlinear separable projections, including two
rational grids with non-geometric weights. The reversed nonlinear
overlap has four native edges and four touching witnesses outside the
common clip. TUnit verifies a closed managed boundary spanning all four
edges and checks the original UV rectangles independently. Other tests
check an affine placement with two nonlinear knot grids and distinguish
a small crossing loop from a positive separation. The WR-75 quartic
also runs against a spline representation of the plane. TUnit checks
the tangent classification after knot insertion, degree elevation and
reversal, and verifies full, clipped, split, and separated traces.

The pinned
`tests/wr75_ssi_tangent_curves.rs::wr75_steinmetz_crossing_points_are_reported`
returns six crossing pieces and two touching witnesses for perpendicular
unit cylinders expressed as rational splines. Both orders of the
inputs agree with the managed result. TUnit verifies the two cylinder
equations, both planes containing the intersection ellipses, four
incident branches at each junction, and both UV lifts. Additional
tests cover a posed pair with axial trims, degree elevation, knot
insertion and axis exchange, and distinguish a crossing junction
from an isolated contact on nonlinear ruled profiles.

The external and internal parallel-cylinder cases in
`tests/issue_395_tangential_contact_corpus.rs::issue_395_second_order_contacts_are_one_tangent_curve`
match the single tangent generator from axial station `-1` to `1`
in both input orders. TUnit also checks opposed ruling directions,
axial trimming and knot insertion, an isolated endpoint, axial
separation, and two crossing generators. For coincident cylinders the
native result has two rim curves and an extra generator on the chart
seam inside the band. The managed result stores the common UV cell
and its two physical rims. The axial-touch variant is a single ring
in both implementations. The native kind is `Coincident` and the
managed kind is `Tangent` for the shared ring with no common area.
Independent cases verify a sheared band with both source charts clipped,
and a band with fractional-linear profile coordinates.

The `sphere_in_cylinder_circle` and `torus_plane_circle` cases from
the same corpus each return one closed tangent ring in both input
orders. TUnit verifies the native spatial samples, analytic lengths,
and original UV lifts. Managed cases also check a shifted angular
window, an isolated angular endpoint, two crossing rings, a common
spherical patch, and a pair of closed spherical charts with shifted
seams. The edited affine plane case verifies a quadrant of the torus
ring across the plane's source knots and discards a second point
witness from the seam.

Both input orders of the corpus `saddle_plane_node` and
`parabolic_cylinders_crossing_node` now match four crossing curves.
TUnit checks the four outer endpoints, the shared junction and both UV
lifts. The managed result records the junction explicitly. Chart edits
verify the branches through inserted knots, axis exchange and reversal.
A displaced saddle verifies the two branches and the open gap between them.

The other local cases from the corpus agree on one tangent line, one
isolated point, or one closed quartic tangent circle in both input
orders. The higher-order native samples use the corpus spatial gate of
`1e-4`. The managed analytic locus and both UV lifts are checked at
`1e-6`.
General singular factors and rank-deficient contacts remain in progress.

## Two planes

`SurfaceIntersections.IntersectPlanes` returns the dimension of the
intersection of two affine plane rectangles. A segment has two
vertices, a point has one, and a common region is a convex polygon
ordered counterclockwise in the first chart. Each vertex carries UV
coordinates in both original charts. Affine interpolation preserves
both lifts, so the maximum vertex residual encloses the error across
the segment or region.

For crossing planes the ordered normals define a line direction.
The line is formed relative to the rectangle centers and clipped in
both UV charts. The closed intervals retain an isolated point when
the ends meet. A nearly parallel pair is treated as coincident only
when its separation stays within tolerance across both rectangles.
The common polygon is clipped against the four coordinate bounds
of the second rectangle and its dimension is classified from the
retained geometry. Plane axes may be scaled, skewed, or oppositely
oriented.

The pinned fixture covers nine cases. The exact Rust clip drops a
zero-length transverse intersection. The endpoint test uses the
same native leader and verifies its single point in the closed
rectangles. For coincident boundaries the native fixture also
contains touching samples outside the common rectangle. The tests
compare samples inside both charts and verify the common edge or
corner independently. Managed cases also exercise an octagonal
overlap, nearly parallel planes, a translated skew chart, and a
thin overlap beside a similarly sized gap.

## Parallel cylinders and coaxial radial surfaces

`SurfaceIntersections.IntersectParallelCylinders` solves the transverse
circle intersection and clips each generator to both angle and height
intervals. It handles internal and external tangency, translates and
reverses the second height interval as needed, and retains isolated
contacts at a shared end. `SurfaceIntersections.IntersectCoaxial`
accepts cylinder and cone pairs in either order and pairs of conical
nappes. It solves for the common height of their linear radius profiles.
A nonzero common radius gives a circle and a shared collapsed section
gives a single apex contact.

Each piece carries a spatial spline and a UV spline on each rational
chart with the same parameter interval. Circles are split at the
chart seams and clipped against both angular intervals. Inside the
rational patches, the first trim uses an affine parameter and the
second uses a rational linear change of half-angle parameter. The
homogeneous lift residual bounds the deviation across the whole
piece. For coincident profiles, overlap rectangles use the coordinates
of both charts. Curve pieces follow the actual angular and axial
boundaries of the common region.

The pinned fixture covers eight parallel cylinder setups, a
cylinder-frustum section, and the coincident profile case. In that
last case the pinned Rust analytic branch returns a seam generator
along the first cylinder's full height. TUnit records that observation
and independently checks the bounded common region and its end
circles. Managed regressions also verify opposite cone axes, sections
clipped across different seams, a common apex, and a crossing within
a short common height interval.

## Equal-radius cylinders with crossing axes

`SurfaceIntersections.IntersectCrossingCylinders` adapts SolidCore's paired
ellipse construction. In the frame of the crossing axes, equality of
the radial distances gives two linear relations between the radial
ordinates. Each relation gives an exact rational ellipse with an axial
height that is affine in the first cylinder's radial coordinates.

The angular windows, axial bounds, and seams of both supports split
each ellipse into bounded pieces. Both UV curves share the parameter
of the space curve. The two chart U coordinates are related by a
rational linear half-angle map within each pair of patches. Combining
that map with the rational quadratic height produces rational cubic UV
trims. Rounded Bernstein coefficients enclose both lift deviations
across each span. The axis separation and radius difference may each
consume a quarter of the model distance tolerance.

The fixture compares six pinned Rust setups with orthogonal, oblique,
and reversed axes and with empty or clipped windows. Geometry is
compared by spatial coverage because the partitions follow each
implementation's chart cuts. The Steinmetz case checks both ellipse
branches through the two crossing nodes. TUnit also verifies lifts in
both charts, isolated height contacts, and swapped inputs with different
seams.

## General cylinder pairs

`SurfaceIntersections.IntersectCylinders` accepts any pair of bounded
circular cylinders. Parallel axes and equal-radius crossing axes use
the analytic line and ellipse solvers. For other pairs, projecting a
generator of the first cylinder into the transverse plane of the
second gives a line intersecting a circle. The two solutions
parameterize the intersection over the first cylinder's angle.

The branches split at angular seams and square-root turns. Fixed
axial limits on either support give projected rings whose intersections
with the other cylinder yield the remaining trim events. A contact
with no retained arc is returned as a point with two UV coordinates.

Each accepted span fits cubic trims inside a pair of rational cylinder
patches. The first composed lift supplies the spatial spline. Rounded
Bernstein residuals bound both lifts over the emitted spans. The
two UV splines and the leader have the same parameter interval.

Seven pinned Rust cases cover unequal radii, skew axes, clipped windows,
separation, and isolated tangency. The native general tracer and the
managed angular branches may divide the same spatial curve differently.
TUnit compares spatial coverage, checks physical component counts
and both UV lifts, and independently solves the implicit cylinder
equation on sampled generators. Additional cases cover swapped charts,
isolated axial contacts, and loops close to external tangency.

## General cone pairs and cylinder-cone pairs

`SurfaceIntersections.IntersectCones`, `IntersectConeCylinder`, and
`IntersectCylinderCone` accept bounded single nappes or cylinders in
either input order. Coaxial supports use the analytic radial-profile
solver. For other axes, substituting a generator of the first support
into the second support's implicit quadric gives a quadratic in height.
Its bounded roots give the intersection branches over the first chart's
angle. The discriminant determines the turns where two roots meet.

Axial boundaries intersect the other support as circular rings.
Angular boundaries intersect it as generator lines. These events
clip both domains and keep the fitted cubic UV curves within rational
patches. The spatial spline uses the composed first lift, and rounded
Bernstein residuals bound the lifts in both charts.

A shared apex can give up to two exact common generators. A full
generator can also coexist with a curved component. Canceling the
common angular factor in the quadratic preserves the curved branch
as it approaches that generator. At the second cone's apex, the
first tangent plane determines candidate limiting directions and the
branch selects the azimuth used by its UV endpoint.

Eight pinned Rust cases cover offset parallel axes, skew axes, angular
and axial windows, common generators, and an isolated apex. TUnit
compares their spatial coverage and checks component counts and both
lifts. It also checks independent generator roots, two contacts at a
shared axial end, tangent generators, and an apex on a shared generator
with the inputs in either order.
