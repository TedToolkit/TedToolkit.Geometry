# Spatial curve approximation

`ICurve3d.ApproximateAsSpline(tolerance, breakParameters, options)` returns
a spatial spline over the requested parameter interval and the maximum
deviation measured at the validation samples. The first and last break
parameters set the interval. Repeated parameters are collapsed. An empty
span uses the natural domain when it has finite positive width. For spline
inputs the routine also cuts at knots where the first derivative or position
can have two different limits.

Each cubic Hermite span interpolates the two in-span endpoint positions
and first derivatives, including zero derivatives at stationary endpoints.
A shared position uses a triple cubic knot. A position jump uses a
quadruple knot and retains both limits.

By default, the tolerance check samples the source at the quarter, half,
and three-quarter parameters of each proposed span and drops each point
onto the cubic using that parameter as a seed. Set
`MatchParameterization: true` to compare positions at the same parameter.
An interval is bisected when it exceeds the tolerance at these samples.
The native minimum step uses the domain width divided by 1,500, with a
second threshold scaled to the end parameter. The managed fitter
also stops when the midpoint cannot be separated in double precision.
It measures seven interior sites on a terminal span and reports the
observed deviation, which can exceed the requested tolerance. The estimate
covers the sampled sites.

A rational circular spline can replace the cubic fit when it passes the
boundary checks and interior samples. Set `RecognizeCircularArcs: false`
to retain the cubic representation. Constant curves yield a degree-one
spline. The default `PreferFewerControls` policy retains the exact source
spline if the candidate has more controls. `ReuseSource` requests the
exact source spline or its requested cut up front. `AlwaysFit` returns the
fit regardless of the input control count. An exact retained result reports
zero deviation. A homogeneous source must have defined projection throughout
the interval. A finite work limit is set by `SegmentBudget`.

## Verification

| Difference | Observed behavior |
| --- | --- |
| Two partial intervals with source retention | Native takes the full source domain for explicit copy and the control-count fallback. Managed extracts the requested interval exactly. |
| Position jump | Native rejects the join. Managed keeps both positions, including when an always-fit cubic is requested. |
| Six deviation diagnostics on otherwise matching geometry | Native can leave the degenerate diagnostic unwritten or carry a sampled deviation from the initial cubic after replacing it. Managed reports the measurement for the returned spline. |

The replay compares 64 generated quartic fits with a closed-form Hermite
error and checks nearest-point error with an independent search. Managed
checks also cover stationary endpoints, a one-sided corner, minimum-width
acceptance, circular replacement, and nonfinite homogeneous projection.
The original projected circle and its knot parameters extend the existing
[`my_test_methods` TUnit mapping](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/HomogeneousControlNetTests.cs).

## SolidCore polynomial fits

`CircularArc3d.EstimatePolynomialControlPointCount` evaluates the bilinear
relative-tolerance table for degrees two through four. The managed API returns
the actual control count. The table itself gives a zero-based last index and
uses sweep angles in degrees, even though `CircularArc3d` stores radians.
`CircularArc3d.ApproximateAsPolynomial` takes an explicit count and accepts
optional endpoints for connections to neighboring curves. It uses
tangent-line geometry or endpoint derivative interpolation when the count
is the minimum for the degree, and least squares for larger counts.

`BSplineCurve.ApproximateAsPolynomial(tolerance, degree, parameterization,
constrainEndpointTangents)` samples each span according to its estimated
second derivative, interpolates the samples, and simplifies the knot vector.
Pass null for inherited parameters. Uniform, chord-length, and centripetal
spacing can change correspondence, while the result retains the active
parameter interval. Quadratic tangent-constrained fits preserve the endpoint
derivatives during simplification. The sampled tolerance governs this fit.
The single-argument overload provides the separate certified cubic route.

The sampled fit also works on `HomogeneousBSplineCurve` with signed or zero
control weights when the whole active interval can be projected. A zero
denominator, including one between samples, prevents fitting. The planar
entry points return a `BSplineCurve2d`. Sampling is limited to 131,072
intervals and accepts cancellation. Circular fits apply the same sample
budget to the requested control count.
[Pinned SolidCore source](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore/src/nurbs/crv_approx.rs)

The [Rust capture](../../tests/Reference/SolidCore/src/curve_polynomial_fits.rs)
and [TUnit replay](../../tests/TedToolkit.Geometry.Tests/PolynomialCurveFittingParityTests.cs)
compare circular control counts, knots and controls, and positions and
endpoint derivatives for sampled fits on a nonunit domain.
[Projective fit tests](../../tests/TedToolkit.Geometry.Tests/ProjectivePolynomialFitTests.cs)
also compare signed weights in 2D and 3D, verify invariance under homogeneous
rescaling, and reject a denominator with a double root. On the zero-control-
weight example the pinned fit returns success with nonfinite positions. Its
positive-weight refinement after a single knot insertion represents the same
curve and supplies finite reference values.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture section-blend --output .reference/section_blend.solidcore.json
TEDTOOLKIT_SECTION_BLEND_REFERENCE="$PWD/.reference/section_blend.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- \
    --treenode-filter '/*/*/(PolynomialCurveFittingParityTests|ProjectivePolynomialFitTests)/*'
```
