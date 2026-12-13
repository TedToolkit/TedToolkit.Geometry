# Straight-spine rounds

`ExactRoundBuilder.TryCreateStraightRound` constructs the cylindrical
portion of a constant-radius rolling-ball round. Each
`RollingBallSupport` supplies an oriented plane or cylinder and a signed
offset equal in magnitude to the radius. The plane normal follows its
parameter axes. A cylinder's normal points away from its axis.

The intersection of the offset supports gives the spine. For two planes
it is a line. For a plane parallel to a cylinder, or for two cylinders
with parallel axes, the cross-section can give two lines. The midpoint
of the caller's hints selects the nearest line and the projected hints
bound its length. Parallelism is accepted within angular roundoff.
Coincident or separated offsets, collapsed radii, and vanishing or
half-turn sections fail to produce a patch.

The feet of the spine on the original supports define the two rails.
Their radial directions define the swept rational circle. The patch
uses physical spine length in U and a unit-interval rational circular
parameter in V. The V boundary at zero belongs to the first supplied
support. Swapping the supports reverses V. SolidCore instead arranges
the rail order to follow positive rotation about the spine. The two
parameter conventions describe the same geometry.

`StraightRoundPatch.ToBrep` makes an open sheet with the two rails and
two circular ends, a cylinder label and exact UV boundary curves. Its
Record can be measured, exported to STEP and tessellated. Body trimming,
corner fill and variable radius have separate porting work.
[Circular-spine rounds](circular-rounds.md) cover the toroidal construction.

The fixed Rust fixture evaluates the closed-form classified spines,
feet and cylindrical patches for six cases. The cases exercise a
right-angle wedge, a skew wedge with mixed offset signs, each
plane-cylinder intersection branch and each branch of two cylinders
with antiparallel axes. TUnit independently verifies signed radius,
tangency at four points per rail, curvature of (1/r), reversal of
support order and rejection of degenerate cases. A round of radius 4
and length 40 measures (80pi) before and after STEP exchange. Its
refined mesh has one boundary, Euler characteristic one and no invalid
edges.

## High-order sections

`ExactRoundBuilder.CreateHighOrderSection` uses the two rail points and the
derivatives of each foot with respect to the offset-radius multiplier at one.
It accepts orders two through four and a finite thumbweight less than one.
SolidCore blends the support Taylor polynomials after rational
reparameterization. Their shared denominator gives the positive control
weights of a Bézier curve of degree `3n + 1` on the unit interval.
The managed construction accumulates the weighted numerators relative to the
first rail and applies a common denominator scale before multiplication.

`TryCreateHighOrderPlanarRound` finds the same spine and feet as the circular
round for two planes. In each cross-section the feet are affine in the radius
multiplier, so their first derivatives are the vectors from the sharp edge to
the rails. The resulting section is translated along the straight spine to
form an exact rational patch. U is the spine distance and V runs from the
first rail to the second. The patch can be exchanged as a spline sheet.

When the thumbweight is omitted, the solver matches the area the circular
round removes from the same wedge. It follows SolidCore's composite Simpson
rule and bisection. At wedge angles close to π the managed target uses a
series expansion in half the angle between the contact radii to avoid
cancellation. The public API uses a nullable shape weight to select equal
area.

The pinned cases exercise the original weight table, general supplied
derivatives, and the exact Rust procedural definition on right and 60-degree
wedges. TUnit checks the independent removed area and the first nonzero
normal derivative at both rails. The planar cases reach order `n + 2`.
[SolidCore observations](../../tests/Reference/high_order_rounds.solidcore.json)

### Contacts on spline supports

`ExactRoundBuilder.TryCreateHighOrderSectionAt` takes a leader parameter
and a UV seed on each support. The leader's point and tangent define the
station plane. The four equations equate the two signed normal offset
positions and put their common center on that plane. A scaled Newton solve
locates the two contacts. A selected knot side pins the corresponding
spline piece at the seed, and open spline axes can continue their endpoint
spans.

The station's Jacobian then solves successive coefficients in the Taylor
series of the two UV pairs as the ball radius is multiplied by a variable
near one. At the highest requested order the foot derivative retains its
normal component. The existing high-order section uses those derivatives
and either the explicit shape weight or the equal-area weight for the
station's wedge.

The pinned comparisons include a plane corner, a parabolic support, the two
sides of a knot with different curvature, an extended endpoint span, and an
inward offset of a rational cylinder. Independent checks put the common
center on both normal offsets and on the leader plane. Closed-form
derivatives of the parabola and cylinder check the first radius derivative.
[SolidCore observations](../../tests/Reference/high_order_rounds.solidcore.json)

### Procedural surface evaluation

`ExactRoundBuilder.CreateHighOrderRoundSurface` creates a constant-radius
definition from the supports, the leader, and one approximate UV contact
curve per support. The leader and seeds share their original parameter units.
U uses their common interval. V runs across the section on [0, 1].

The first U partial accounts for the motion of the station plane, including
the leader's changing tangent. At each radius order, the station's Jacobian
also solves the rate of the contact coefficients along the leader. When the
thumbweight is omitted, implicit differentiation of the equal-area equation
supplies its rate for the same station. When a support knot is crossed, the
chosen leader side and the seed direction select the spline span.

Fixed Rust jet comparisons cover a curved leader on a polynomial graph and
a rational cylinder, each paired with a tilted plane. They exercise G²
through G⁴, fixed and equal-area weights, and both selected limits at a
support knot. The independent TUnit checks use finite differences at
interior stations. The fitted form and its deviation certificate remain
separate migration work.
[SolidCore observations](../../tests/Reference/high_order_rounds.solidcore.json)

`ExactRoundBuilder.CreateCircularRoundSurface` evaluates the G¹ circular
branch using the same contact solve. An optional `BSplineCurve` supplies its
X coordinate as the radius in the authored U parameter. The common interval
includes that law, and the signed offsets select the contact sides.

With a variable radius, the section circle belongs to the rolling-ball
envelope. Its center lies along the tangent to the ball center's path, and
its plane contains both contact points. The first U partial differentiates
that construction using the ball center's first two derivatives. The same
contact Jacobian solves both derivatives. V uses the rational quadratic arc
parameter.

Pinned cases cover constant and rational varying radii on a graph and a
cylinder against a tilted plane, plus both one-sided limits at a kink in a
piecewise-linear law. The independent planar case checks that the section
lies on both the ball and its touch plane. Other tests check the common
domain, finite differences and rejection of a zero radius.
[SolidCore observations](../../tests/Reference/high_order_rounds.solidcore.json)

`ExactRoundBuilder.CreateChamferSurface` evaluates the order-zero branch.
It accepts the existing `ExactChamfer` size types for two setbacks, a first
setback and angle, or chord length. The reference wedge converts those sizes
to two positive normal offsets. The factory selects each offset direction
explicitly and rejects dimensions that fold across the wedge. The signed
offset pair stays fixed along U, so the actual setbacks can vary along
curved supports.

The same Newton system solves the two rail contacts in each station plane.
V interpolates linearly between those contacts. The first U partial
interpolates their velocities, obtained from the station Jacobian. TUnit
replays the Rust size conversions, invalid inputs, curved-support partials
and the two evaluations at a support knot. A closed-form plane example
checks the chord and both partials with opposite signed offsets.
[SolidCore observations](../../tests/Reference/high_order_rounds.solidcore.json)

### Definition and spline form records

`SurfaceConverter` reads and writes each of the three procedural definition
types. A `ProceduralBlendSurface3d` also carries a B-spline form, the supplied
deviation bound, and an affine map from the form's chart to the definition.
The map can swap axes and reverse either parameter. Its image must stay in
the definition's domain. Point and first partial evaluation use the exact
definition and the requested side along the mapped leader axis. Evaluate
`NurbsForm` to use the stored spline directly.

Standalone definitions keep their original chart and signed offsets,
including variable circular radius laws and chamfer dimensions. Certified
spherical operands retain their spline chart and are checked again on
import. The standalone paired form record retains the supplied bound.
[Round-trip tests](../../tests/TedToolkit.Geometry.Tests/SurfaceConverterTests/ProceduralBlendRecordTests.cs)

### Certified B-rep chamfer and round faces

`Brep.WithProceduralBlend` certifies the existing face form against a
straight-leader chamfer or round between two affine planes before
attaching its definition. The two normal offsets
and the leader plane determine a unique contact station. The contacts
translate along the offset-plane intersection. The certificate compares corresponding
parameters on each Bézier rectangle. It encloses the homogeneous residual
with outward-rounded intervals and subdivides when the initial control
hull is too loose. Positive weights carry the bound to the whole
rectangle.

`CircularRoundSurface3d.TryCreatePlanarSplineForm` builds a degree-one by
degree-two rational net in the leader and section parameters. The middle
section weight is the cosine of half the angle between the two contact
radii. `HighOrderRoundSurface3d.TryCreatePlanarSplineForm` builds a
degree-one by degree-`3n + 1` rational net. On two planes, the foot position
is affine in the radius multiplier. The section coefficients use its
first increment and the fixed or resolved equal-area thumbweight. The
blossom restricts the numerator and weights together on clipped or
reversed sections before computing the residual.

For a circular round with an affine radius, the ball center has constant
velocity. Its envelope section remains perpendicular to that velocity,
and its rational weight stays constant. The section's three homogeneous
numerators vary linearly with the leader parameter. The same certificate
therefore applies to a clipped face within one affine span of a
degree-one radius law. At a slope break, the interval overload of
`TryCreatePlanarSplineForm` builds each side with its own limiting
section. Import and similarity transforms preserve the chosen face
interval.

For a nonlinear polynomial or rational span, the rails and the Cartesian
middle section control remain rational functions of the authored parameter.
The middle section weight is the square root of a ratio of two Bernstein
polynomials. A cubic fitted to its endpoint values and slopes is accepted
only when the interval residual of its square bounds the induced surface
error. If needed, an axial span subdivides and repeats the fit. The B-rep
import recomputes that allowance and adds it to the homogeneous form
residual over the mapped face.

At an interior knot, continuity of the radius and its first derivative
allows the adjacent spans to share one section. The fit aligns the
homogeneous scales before sharing the endpoint row. Import uses the
original law knots to partition the mapped face and encloses their inverse
images when those fall between representable parameters. The exact
definition retains its one-sided leader derivatives. The interval overload
can end at a slope break and build the face on either side.

Face records carry the definition, parameter map and deviation bound as
part of the face and recheck the certificate on import. The modeled
rectangle, trim loops, and spline form remain available. UV transposition
updates the map, and a reflected uniform scale rechecks the mapped
definition. The trimmed face distance query subtracts the certified
deviation from its spline lower bound.

The pinned fixture builds procedural chords, circles, and high-order
sections in Rust, including linear and quadratic radius laws and the
section at an interior law knot. It exports each sheet and imports it
again before sampling.
Both implementations refuse a chart that
changes which contact stations the same spline parameters represent.
Independent tests include a rational spline on the same plane whose
weighted parameter exceeds a smaller bound. A cropped G⁴ round with an
oblique guide is also checked after elevating the section degree to 45
and reversing its chart.
[B-rep face tests](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/CertifiedBlendFaceTests.cs)

### Certified cylindrical supports

`CircularRoundSurface3d.TryCreateStraightSplineForm` and
`HighOrderRoundSurface3d.TryCreateStraightSplineForm` also handle
constant-radius rounds between a plane and a parallel cylinder or between
two parallel cylinders. `ChamferSurface3d.TryCreateStraightSplineForm`
builds the bilinear chord between the rails on the same supports, with
independent offset distances for the two sides. It also supports two
planes. The offset cross-section on cylindrical supports has two
regular intersections. A constant angular UV seed on each cylinder
selects the branch. The face certificate uses outward-rounded intervals
to enclose the selected intersection, the two contact radii, and the
section's rational weights. For G² through G⁴, it also encloses the
contact Taylor coefficients obtained from the offset intersection and
projects the highest coefficient onto the support normal. The section
uses the same rational reparameterizations as the planar case.
Exact axis alignment determines when the
intersection translates along a line. The leader may be oblique to that
line when its station planes still meet the line transversely.

Record preserves the analytic cylinder parameters and the angular seeds.
A reflected similarity changes the cylindrical axial coordinate while
keeping its outward offset sign. With moving angular seeds, exact
evaluation uses the local station solver and its analytic cylinder
partials. The straight form certificate requires an unambiguous fixed
branch. The pinned tests certify and reimport a sheet for each of the two
branches in both support configurations. They compare points and both
first partials for unequal-offset chamfers, circular sections, and G²
through G⁴ sections with a fixed or equal-area shape weight. Independent
checks verify the support contacts, reflected placement, and agreement
with the numerical station solver for oblique sections, including
opposite offset signs.

For a spline radius law, the same branch defines the ball center as the
intersection of two offsets and the station plane. Its derivative fixes
the touch-circle plane. A cubic Hermite patch in U fits the homogeneous
controls of the quadratic section in V. Interval Taylor coefficients
bound the fourth derivatives over each span, including the middle
weight. Subdivision tightens the Hermite bound, and the Bernstein
residual certifies the stored spline against that enclosed patch.

The pinned variable-radius fixtures build and reimport linear and
multispan rational laws on both support pairs. TUnit independently
measures the envelope radius, checks that the section lies in the plane
normal to the center velocity, and verifies a cropped, swapped and
reversed form with an oblique leader. A slope kink can be certified on
each side separately. The certificate requires a regular offset
intersection and a positive touch-circle weight throughout the range.
### Certified spline supports

Circular rounds can use a polynomial or rational spline against a
plane or another spline. `CircularRoundSurface3d.TryCreateSplineForm`
accepts a regular spline leader and an optional spline radius law. The
same contact equations determine the two feet. Each candidate interval
extracts the support's active Bézier cells and encloses its polynomial
or rational UV seed curves.
A preconditioned Krawczyk contraction proves a unique contact pair for
every station and keeps the seeded Newton iteration in that tube.
Interval linear solves then bound the contact coefficients through
fourth order for the homogeneous Hermite error. With a radius law, the
fifth contact coefficient bounds the fourth derivative of the center
velocity used for the touch circle. The leader and radius-law knots
split the station intervals. A joined constant-radius form requires a
continuous leader tangent. A joined variable-radius form also requires
a continuous second leader derivative and a continuous radius slope.
B-rep attachment and import repeat the proof and bound the difference
from the stored form in the mapped chart.

The six pinned Rust sheets cover polynomial and rational supports
against a plane, a pair of curved splines, and curved leaders and
multispan rational radius laws both separately and together. TUnit
checks both first partials and the touch-circle geometry. It also
checks cropped and reversed charts, clipping at a second-derivative
jump in the leader, and refusal of underdetermined contacts.

### Fixed-weight high-order spline supports

`HighOrderRoundSurface3d.TryCreateSplineForm` builds a cubic Hermite form
along a straight or regular spline leader for orders two through four.
The contact proof encloses the same Jacobian along the leader. With the
radius written as `r * (1 + tau)`, it solves for the coefficients in
the radius multiplier using that Jacobian. Differentiating each solve
along the leader bounds the mixed coefficients used by the fourth-order
Hermite remainder. The highest radius coefficient is projected onto
the support normal before constructing the rational section. Its
degree across the section is `3 * order + 1`.

The pinned fixtures build and reimport a G² polynomial spline and
plane, a G³ round between two curved spline supports, and a G⁴ round
with a curved rational leader. Tests also check contact through fourth order
against the polynomial support and reimport a cropped, swapped and
reversed G⁴ chart. The [crossing certificate](#support-knot-crossings)
covers smooth knots along the contact path.

### Equal-area spline supports

Omitting the thumbweight uses the equal-area weight at each station.
The angle between the oriented contact normals determines the target area.
The proof encloses the derivatives of the same composite Simpson
quadrature used by SolidCore. An interval Newton step encloses the
weight on the decreasing branch of the area function. The implicit
equation bounds its Taylor coefficients through fourth order in the
leader parameter.

The Hermite form divides each homogeneous section by its rail weight.
This gives adjacent spans the same homogeneous scale along their shared
section and keeps the derivative of the scale in the error bound.
The endpoint Hermite tangents use narrow bounds on the local weight.
Record import repeats the proof in the face's chart. The certificate
requires a regular wedge and sufficient support continuity along the
contact path.

The [pinned Rust fixtures](../../tests/Reference/equal_area_spline_rounds.solidcore.json)
rebuild and reimport a G² sheet on a polynomial support, a G³ sheet with
a curved leader, and a G⁴ sheet between two spline supports.
[TUnit](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/CertifiedBlendFaceTests.cs)
compares both endpoint weights, points, first partials, and refusal of
an invalid chart. A separate case checks a cropped and reversed form
and its Record round trip.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture equal-area-spline-rounds --output .reference/equal_area_spline_rounds.solidcore.json
TEDTOOLKIT_EQUAL_AREA_SPLINE_ROUNDS_REFERENCE="$PWD/.reference/equal_area_spline_rounds.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CertifiedBlendFaceTests/*equal_area_spline_round*'
```

### Support knot crossings

When the support knots preserve the continuity needed by the Hermite
remainder, the certificate cuts the contact enclosure into the active
Bézier cells. It bounds the Taylor coefficients on each cell and takes
their interval hull. The fourth derivative may have different one-sided
limits. The section and its first three station derivatives remain
continuous. Blending at both ends of the parameter's constant-coefficient
interval keeps the Bézier recurrence tight on the contact rectangles.

When a support knot leaves the section C¹ but can change its higher
derivatives, the fit searches for a station where the foot reaches
the knot. The bracketed secant solve pins the incoming cell, continues
it to the knot, and checks the outgoing cell before splitting the fit.
A contact box can still touch both cells because of rounding or its
width. It then uses the piecewise second derivative and the continuity
of the first derivative to bound the cubic Hermite error. This bound
also applies to the homogeneous weight.

A support with one fewer continuous derivative can leave the section
position continuous while its station tangent jumps. The section
position comes from the solved contact, and the requested side of the
support supplies the tangent. The fit shares the position row at the
join and uses the separate tangents for the adjacent Hermite controls.
The proof subtracts a linear term, encloses the piecewise first
derivatives and both endpoint tangents, and refines the spans around
the join until the bound holds.

The pinned Rust fixtures cover a G² round crossing a simple knot on
degree-six, degree-four and degree-three supports. The managed tests
compare the crossing, points, first partials and invalid chart refusal.
They verify the fitting bound around the join, including the fitted
net's two tangent limits in the degree-three case, and reimport the
cropped, reversed and axis-swapped forms. [Rust observations](../../tests/Reference/spline_round_knot_crossing.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/CertifiedBlendFaceTests.cs)

For the G³ case on the degree-three support, the section position
jumps at the knot. The fit shares the outgoing control row as in
SolidCore. Near the crossing, separate contact enclosures and Hermite
patches cover the two continued support cells. Recertification bounds
the stored net's rational Bernstein residual against each patch,
including its outgoing row where it is compared with the incoming
branch. Subdivision restricts the two checks to the spans that can
reach both branches.

On a C¹ support, the offset map is continuous and its Jacobian can
jump. The hull of the two cell Jacobians bounds the change of the
offset map along a segment. The same hull proves that either
one-sided Newton step stays in the verified contact tube.
The G² and G³ degree-two fixtures meet the bounds returned by the
pinned Rust builds, approximately `2.8092e-5` and `1.1875e-5`.

The regressions check the offset map's continuity and Jacobian
jump, both one-sided section positions and partials, the
outgoing spline row, and a reversed, transposed chart. They also
check that construction and Record import refuse a bound smaller
than half the observed separation. This proof covers a single
position-jump knot in each contact box with a continuous offset map.
Crossings with discontinuous offset normals and simultaneous
position jumps remain open. [TUnit tests](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/CertifiedBlendFaceTests.cs)

An exploratory C⁰ round duplicates the interior V knot of the
degree-two C¹ support and adds a height term of `0.002 * max(2v - 1, 0)`.
The pinned G² builder returns a form with a bound of about `1.52e-9`.
Native Record import rejects that form at the returned bound and
again with a bound of `0.001`.
