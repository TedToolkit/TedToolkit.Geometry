# Curves on surfaces

`CurveOnSurface` maps a UV spline through a `BSplineSurface`. It implements
`ICurve3d` and uses the spline's original parameter interval. The X and Y
coordinates of the input spline are U and V. The stored parameter curve
has its Z coordinates cleared.

```csharp
var trace = new CurveOnSurface(surface, uvSpline);
var uv = trace.EvaluateUv(t);
var position = trace.Evaluate(t);
var jet = trace.EvaluateJet(t, SplineKnotSide.Left);
```

`SplineKnotSide` selects an approach along the curve's parameter axis. For
each UV coordinate, the sign of the first nonzero Taylor term through the
evaluated order determines its surface knot side. If the traversal
increases V and decreases U, each axis can
approach its knot from a different side. The upstream routine passes a
single side to both axes. Managed evaluation follows the geometric limit
along the curve. At a curve endpoint the approach comes from within the
parameter interval.

`BSplineSurface.LiftCurve` uses the same composition in its Hermite fitter.
It tracks surface crossings while constructing a spatial B-spline
approximation with a sampled model-space deviation. Use `CurveOnSurface`
to evaluate the exact composition at the original curve parameter.
[Curve lifting](surface-curve-lifting.md)

## Surface data along the curve

At an interior surface knot where the first UV derivative vanishes,
the surface data evaluators look through the normalized Taylor
coefficients of the active curve piece. This distinguishes a touch
from a crossing even at a higher-order stationary contact. A UV
coordinate held exactly on an interior knot uses the requested side.
Knot comparisons use the evaluated double-precision UV coordinates.
A mapped point at the clipping rectangle's edge uses its in-rectangle
side. A collapsed surface uses the surface normal evaluator's
limiting-direction policy and returns `false` if no normal is found.

## Breaks and continuity

`GetBreaks` returns the distinct UV spline knots, contacts with surface
knot lines, and contacts with the clipping rectangle. A trace that
follows a knot line over an interval contributes the two ends of that
interval. Coincident events at the same parameter share one break.
Each record gives the original UV knot multiplicity and the nominal
multiplicity for a cubic approximation. Natural ends have nominal
multiplicity four. Interior UV knots use their original multiplicity
adjusted to cubic degree, with a minimum of one. Surface contacts
without a UV knot use two. `GetCubicKnotCount` sums the nominal values.

Both queries accept a closed subinterval and return the original breaks
within it. An interval without breaks returns an empty array. The curve
stores the natural break geometry and applies the requested interval on
every call. SMLib v1.0.2 can return the full list and change nominal
multiplicities after an earlier query has initialized its cache.

## Spatial spline approximation

Use the existing `ApproximateAsSpline` extension with a
`CurveOnSurface`. Its result contains a `BSplineCurve` and the maximum
sampled deviation. With no cuts, it fits the natural interval. Supply a
nondecreasing sequence of cuts to choose a subinterval and interpolation
parameters. The fit includes the natural breaks within that interval.

```csharp
var fit = trace.ApproximateAsSpline(0.002,
    options: new(MatchParameterization: true));
```

Each curve can reuse its most recent fit when the requested tolerance,
options and complete cut list match. The cached spline is immutable.
Requests that differ in interval or options fit independently.

Both implementations meet their respective sampled tolerances in the four
natural-domain and four subinterval fixtures, with two modes on each natural
domain. Each fit has 65 paired native and managed witnesses and 257 managed
checks across its interval. The largest measured managed deviations are
`0.001806` for natural matching, `0.001932` for natural spatial fitting, and
`0.000993` for explicit subintervals. The rational spatial fit reaches
`0.005467` at equal parameters while staying within the requested `0.002`
spatial distance.

The ordinary crossing matches the native span partition. At the
opposed-direction corner, the managed Hermite fit uses seven controls
for the natural domain. The native fit uses 49. Both agree with the
exact trace within `3e-15` at the compared natural-domain samples.
Independent samples on either side of each natural break verify the
managed tangents. Analytic cases cover a true UV jump, a constant
curve, circular replacement, budget failure, and concurrent requests.

## Approximate bounds

The replay checks eight native enclosures and 2,056 point and tangent
samples on the exact traces. All managed spatial and angular boxes
contain the corresponding samples to roundoff. Three natural-domain
world boxes agree with the native world boxes within `3.1e-15`.
For subintervals, the native routine includes the controls of whole
supporting spans. The managed routine builds its hull at the requested
limits. At the opposed-direction corner, different Hermite partitions
change the natural-domain world bounds by `0.138889` model units.
The managed polar box for that corner's subinterval remains bounded
where the native result is unbounded. Both enclose the sampled tangent
directions. Separate fixtures cover lines, singleton intervals, fixed
points, discontinuous traces, and forced tessellation after a fitting
budget failure.

## Point drops

```csharp
var drop = trace.DropPoint(target,
    new(Query: CurvePointQuery.Intersect, DistanceTolerance: 0.0001),
    searchInterval);
```

All 24 native outcomes and parameters agree. The largest parameter
and point differences are `4.74e-14` and `9.05e-14`, respectively.
The four endpoint snaps have actual distances between `0.00043205`
and `0.00065089` while the pre-snap distances are zero to roundoff.
Analytic checks cover two branches, a one-sided jump, a singleton,
a corner without a normal projection, an ineligible snap direction,
and a stationary trace with an explicit seed.

## Parameter editing

```csharp
var trimmed = trace.Extract(searchInterval);
var (reversed, reverseInterval) = trace.Reverse(searchInterval);
var unitTrace = trimmed.Reparameterize(new ParameterInterval(0, 1));
```

The replay verifies 12 native edits, including the reflected witness
intervals, active domains, and UV positions. Of the 228 jets through
third order, 225 agree directly within `2.88e-14`. At three exact
surface-knot crossings, the managed derivatives follow the direction
of the UV curve along each axis. Native samples approaching from both
sides independently verify both limits. Separate checks cover the
affine chain rule, a cut at a UV jump, adjacent representable cut
parameters, unclamped rational splines, and reuse of the original fit.

## Spatial mapping

The replay checks eight operations, using nonuniform scale followed by
placement and reflection in an oblique plane. Of the 152 jets through third
order, 150 agree within `2.72e-14`. Two opposed-direction surface-knot
crossings use the corresponding native one-sided limits. The original
`my_test_cs_nurb` surface mirror check runs in TUnit using its pinned surface
fixture and comparing the reflected control net.

## Projection onto a plane

```csharp
var projection = PlaneProjection3d.Perspective(planePoint, planeNormal, eye);
if (trace.TryProjectOntoPlane(projection, liftTolerance: 5e-6, out var image) &&
    image.TryEvaluate(parameter, out var point))
{
    // Use the finite image point.
}
```

An invalid projection, a failed lift, or an image entirely at infinity
returns false. When only some parameters project to infinity, the
homogeneous curve remains available and `TryEvaluate` identifies
the undefined Cartesian points. Perspective changes each weight by
the control's signed depth, including for a polynomial lift.
[Spline plane projection](curve-plane-projection.md)

The replay checks 12 native projection outcomes. Four parallel images
agree at 264 sampled positions within `8.1e-15` model units. At two
opposed-direction crease limits, native samples on the original trace
verify the projected tangents. The rational parallel fixture has a
maximum sampled point-to-image distance of `3.23e-6` model units. The
two exact rational perspective cases match projected control nets up
to a common scale, including the case with an interior pole. Both
implementations reject a tangent parallel direction, an eye on the
target plane, a trace entirely at infinity, and a collapsed lift.

## Normal gap and lateral deviation

```csharp
var gap = trace.EstimateMaximumDeviationTo(spatialCurve,
    traceInterval: new ParameterInterval(0, 1),
    options: new CurveOnSurfaceGapOptions(SampleCount: 25, StopAbove: 0.001));
double normalGap = gap.NormalWitness.SignedNormalDistance;
double lateralDeviation = gap.LateralWitness.LateralDeviation;
```

The result carries separate witnesses for the largest normal magnitude
and the largest lateral deviation. The normal witness retains its sign
relative to the oriented surface normal. Each witness records both
points, their parameters, and the evaluation sides. The search stops
when either component strictly exceeds `StopAbove`. A count of zero
uses a uniform grid sized by the distinct knots of the two curves.
The native routine disables its post-sampling refinement. Both modes
report the extrema found at the measured samples.

The replay checks 16 native outcomes. Normal and lateral magnitudes
agree within `5.56e-17` model units. The 30 paired witnesses agree in
parameter after mapping the circular cases to radians. Their largest
position difference is `5.56e-17` model units. The two fully aligned
line cases can select different samples for an effectively zero lateral
maximum. In the reversed target case the native normal magnitude is
`0.5` and the managed normal component is `-0.5`. Independent checks
cover a UV clip, the inward normal at a restricted crease endpoint,
the normal segment's finite range, and equality with the stopping
threshold.

## Endpoint deformation

```csharp
var attached = trace.DeformEndpointsOnSurface(start: point);
var spatial = trace.DeformEndpoints(start: new CurveEndpointTarget(point, direction));
```

`DeformEndpoints` fits the trace in model space at a tolerance of
`5e-6` and then applies the spline endpoint edit. It accepts spatial
positions and tangent directions. Either API returns the original
trace when no edit is requested. The native surface-preserving
path accepts position changes and leaves tangent-only requests
without an edit.
[Spline endpoint deformation](curve-endpoint-deformation.md)

The replay covers 11 native edits. Six forward, opposite, and
tangent-only surface cases agree in position within `6.03e-12` model
units. Two folded-surface cases stay on the seeded sheet even though
the global drop is nearer on another sheet. For the clipped oblique
plane, managed finds the constrained closest UV `(.25, .175)`.
Native projects over the whole patch and returns `(.1, .25)`, outside
the trace's rectangle.

Both spatial cases meet their position and tangent direction targets.
Their undeformed fits stay within `5e-6` at the verification samples.
The managed fit includes the trace's natural breaks. The native
endpoint operation supplies only the outer bounds to its fit. The
resulting knot layouts give different displacement fields. The final
position gaps at corresponding parameters reach `0.210` and `0.0818`
model units. Replaying the managed deformation on the same native
fitted control nets reproduces the native position and first derivative
within `2e-15` model units and `7.27e-14` model units per parameter unit,
respectively.

[Surface-normal curve crossings](surface-projected-crossings.md) use
the surface tangents and their rates along the UV trace.

## Certified lifts on offset surfaces

`OffsetSurface3d.TryCertifyLift` bounds the model-space deviation between a
UV curve lifted on an offset surface and a spatial curve over their common
parameter interval. It supports plane, cylinder, cone, sphere, ring torus,
linear extrusion, placed revolution, Cartesian B-spline and homogeneous
B-spline bases. UV coordinates on a spline surface are clamped to the
active chart. A UV curve can be a `Line2d`, spline, or `ConicCurve2d`.
The spatial curve can be a line, segment, spline, circle, ellipse, circular
or elliptical arc, parabola, or hyperbola.

Each smooth part composes outward-rounded position and derivative
enclosures on its Bézier cell. At an interior knot, the proof can use
the derivative hull across cells. When a coordinate is monotone it also
bounds the total offset jump by summing the one-sided normal differences
times the signed distance. A direct position enclosure covers clamped
and nonmonotone parts. A zero offset evaluates the basis position
without needing a normal. On a radial basis the proof builds the normal
from the signed chart derivatives. It keeps the normal orientation on both
cone nappes and requires a regular chart for a nonzero offset. Conics keep
their authored parameters throughout the proof. The proof checks each
endpoint in addition to the interior limits. At an interior spline break
that ends the requested interval, the endpoint uses the outgoing span.
For a polar elliptical arc it uses the authored endpoint.

Nested offsets preserve the orientation of each intermediate surface,
as in SolidCore's STEP evaluator. The proof compares the cross product
of the displaced tangents with the original unit normal at each layer.
If the sign is certified, it composes a signed distance in that part of
the chart. An indeterminate sign triggers subdivision. A nonzero outer
offset needs a regular inner surface. At a C¹ spline knot the tangent
plane is continuous and the curvature can jump. The proof checks both
one-sided displacements because the two intermediate normals can face
opposite directions.

For a swept basis the enclosure composes the original line, polyline,
conic, or spline profile with the UV curve. Its offset direction is the
normalized cross product of the two placed tangents in authored U and V
order. A finite profile admits the exact endpoints when its UV coordinate
is proved inside the chart. The one-sided range of each affected profile
span contributes to the bound at a knot or wrapped seam. At a seam or
snap strip the proof can use the direct position enclosure.

The pinned observations cover offset partials up to second order, the
geometrically smooth rational arc join, and a C⁰ crease. TUnit also
checks lift acceptance and refusal around an interior error peak,
both sides of the crease, clamping, and a zero offset on a singular
basis. [Rust observations](../../tests/Reference/offset_lifts.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/CertifiedLiftTests.cs)

The analytic observations compare positions and composed derivatives
through second order. The radial fixtures evaluate the native offset in
its STEP chart and convert angular units to radians for the managed
comparison. TUnit also checks exact circular lifts, refusal for a displaced
arc, a reversed polar elliptical arc, and the negative cone nappe.
The infinite-line observations check the STEP parameter origin and speed
for both planar and spatial lines.
[Rust observations](../../tests/Reference/analytic_offset_lifts.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/AnalyticLiftTests.cs)

The swept observations use SolidCore's STEP extrusion derivatives and
placed revolution derivatives to construct oriented offsets. They compare
position and composed derivatives through second order. The tests also
cover straight and circular lifts, a negative-weight profile, finite
profile endpoints, a wrapped seam, and refusal at singular or out-of-range
inputs.
[Rust observations](../../tests/Reference/swept_offset_lifts.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/SweptLiftTests.cs)

SolidCore's native kernel also has an algebraic convention for two
layers. It sums both distances against the original base. A single
`OffsetSurface3d` with their sum represents that convention. The nested
fixture captures kernel offset points and STEP offset points around a
normal inversion. TUnit also checks successive inversions, a collapsed
inner cylinder, a singular interior parameter, and an outer jump at
a C¹ knot.
[Rust observations](../../tests/Reference/nested_offset_lifts.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/NestedLiftTests.cs)

`OffsetSurface3d.PrepareBasisExtension` prepares the SolidCore ruled
continuation for a UV window. Each call returns an immutable offset
that can be evaluated or certified. `FromOriginal` grows the available
boundaries from the original chart by powers of two. `FromCurrent`
continues the stored net by a chart width past each requested exterior
coordinate. Both modes append G1R strips in steps of up to 90 percent
of the current axis length. Periodic directions wrap and marked
singular sides clamp. Evaluation uses the original net inside its
rectangle and the prepared net outside it. Further finite out-of-range
coordinates clamp to the available net until another window is prepared.

The extension fixture compares the clamped offset, current-net growth,
rational growth from the original net, growth order, and periodic and
singular-side routing. The TUnit lift cases cross the original boundary
with a straight spatial curve, repeat it on nested offsets, and follow
an exact rational circle through a wrapped chart.
[Rust observations](../../tests/Reference/extended_offset_lifts.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/ExtendedLiftTests.cs)

`SurfaceOfRevolution3d.CreateSplineOffset` supplies the exact revolution
definition together with its rational chart. Preparing the offset in
`ContinueAnalytically` mode appends straight generator spans for
cylinders and cones and rational circular spans for spheres, tori, and
recognized circular generators. The continuation preserves the
original knots and evaluation. Closing a partial rotation splits
the missing angle equally between both ends. The closed rotation
wraps in the spline chart, including after multiple turns. Either
spline axis can carry the rotation. Selecting a different continuation
family rebuilds the extension for the newly requested window.

The pinned comparisons check points and active domains on a
294-degree cylinder, a 60-degree cylinder before and after closing,
a cone, a sphere, a torus, and a revolved semicircle. TUnit also
certifies an offset circle across the original boundary and after
three wraps.
[Rust observations](../../tests/Reference/analytic_offset_extension.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/AnalyticExtensionTests.cs)

`RoundStationSupport.FromRevolution` uses analytic continuation in the
seeded rolling-ball contact solve. Each station owns its prepared net
and grows it as an iterate leaves the source chart. The solve uses the
intersection of the available range and SolidCore's closed-turn
interval. Rotation wraps once the full turn is available. A continued
circular generator uses a bounded interval so its repeated spans
supply one set of contact coordinates.

`RollingBallSupport.FromRevolution` prepares a fixed contact window for
a blend definition. Both evaluation and certification use the same
spline, and Record exchange carries that prepared net. The fixed
window uses coordinates within the prepared chart. Nonzero window
axes are extracted as the spline's active intervals, which puts
unused continuation joins at the boundary or outside the support.

The pinned observations use SolidCore's continued spline and
`gn_solve_station_with`. They compare the center, parameters, feet,
normals, and radius derivatives for a contact beyond a 60-degree
cylinder and a G⁴ contact on a wrapped 294-degree cylinder. TUnit
checks the transposed chart, the bounded circular generator, and
certification and Record round-trip with a prepared exterior contact.
[Rust observations](../../tests/Reference/analytic_round_stations.solidcore.json)
[TUnit tests](../../tests/TedToolkit.Geometry.Tests/OffsetSurfaceTests/AnalyticRoundStationTests.cs)

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture offset-lifts --output .reference/offset_lifts.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture analytic-offset-lifts --output .reference/analytic_offset_lifts.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture swept-offset-lifts --output .reference/swept_offset_lifts.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture nested-offset-lifts --output .reference/nested_offset_lifts.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture extended-offset-lifts --output .reference/extended_offset_lifts.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture analytic-offset-extension --output .reference/analytic_offset_extension.solidcore.json
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture analytic-round-stations --output .reference/analytic_round_stations.solidcore.json
TEDTOOLKIT_OFFSET_LIFTS_REFERENCE="$PWD/.reference/offset_lifts.solidcore.json" \
TEDTOOLKIT_ANALYTIC_OFFSET_LIFTS_REFERENCE="$PWD/.reference/analytic_offset_lifts.solidcore.json" \
TEDTOOLKIT_SWEPT_OFFSET_LIFTS_REFERENCE="$PWD/.reference/swept_offset_lifts.solidcore.json" \
TEDTOOLKIT_NESTED_OFFSET_LIFTS_REFERENCE="$PWD/.reference/nested_offset_lifts.solidcore.json" \
TEDTOOLKIT_EXTENDED_OFFSET_LIFTS_REFERENCE="$PWD/.reference/extended_offset_lifts.solidcore.json" \
TEDTOOLKIT_ANALYTIC_OFFSET_EXTENSION_REFERENCE="$PWD/.reference/analytic_offset_extension.solidcore.json" \
TEDTOOLKIT_ANALYTIC_ROUND_STATIONS_REFERENCE="$PWD/.reference/analytic_round_stations.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/(CertifiedLiftTests|AnalyticLiftTests|SweptLiftTests|NestedLiftTests|ExtendedLiftTests|AnalyticExtensionTests|AnalyticRoundStationTests)/*'
```
