# Cubic construction and open B-spline interpolation

`BSplineCurve.Interpolate` computes a polynomial control polygon
that passes through the supplied points. The degree defaults to
three. Generated parameters run from zero to one. Uniform spacing
allows repeated points. Chord-length spacing uses 3D chord lengths
and centripetal spacing uses their square roots. The two distance
modes require consecutive points to be more than `1e-12` apart.
The explicit-parameter overload takes one strictly increasing
parameter per point and retains the supplied interval.

The generated-parameter overload accepts separate arrays of
derivatives at the start and end, starting with the first derivative.
Each derivative order must be below the requested degree, and the
combined number of point and derivative constraints must exceed the
degree. These constraints specify vector magnitudes in spline
parameter units. The number of controls equals the number of
constraints. The spline is clamped at both ends.

| Managed operation | Pinned native path |
| --- | --- |
| Interpolate from sample points and a spacing rule | `SmApiCreateCurveInterpPoints`, `N_FitCalcCrvParamValues`, and the point-only branches of `N_FitCrvHighDerivs` and `N_FitCrvInterp` |
| Interpolate from explicit parameters | The point-only branch of `N_FitCrvKnotsAndTangents` with generated knots |
| Interpolate endpoint derivatives | The open endpoint-derivative branch of `SmBSplineCurve::InterpolatePoints`, `N_FitCrvHighDerivs`, and `N_FitCalcKnotsHighEndDerivs` |

## Verification

[`Should_use_the_supplied_controls_and_require_at_least_four`](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/CreateCubicFromControlPointsTests.cs)
is the single TUnit counterpart to `TestSmCreateCurve`. The managed
assertions check the original control polygon, its expanded knots and
the rejection of all four insufficient polygon sizes. The unmodified
native regression also checks the stored `SM_KT_UNSPECIFIED` tag.
The managed curve stores the actual knot vector and has no knot-type tag.

The replay independently verifies interpolation residuals and endpoint
derivatives on 150 generated curves. It checks a known quintic
polynomial reconstructed from positions and endpoint derivatives,
and a 4,097-sample interpolation that exercises the banded solve.
The interpolating cases of `TestSmCreateCurveInvalidInputs` keep their
aggregate test ownership.

[Hermite interpolation](curve-hermite.md) constrains the first
derivative at every sample, including rational curves with explicit
weight values and weight derivatives.
[Endpoint interpolation](curve-endpoint-interpolation.md) accepts
explicit parameters or computed chord-length parameters with endpoint
directions or derivatives and suggested knots.
[Closed interpolation](curve-closed-interpolation.md) supplies
or estimates matching derivatives at the two ends of the fitted curve.
