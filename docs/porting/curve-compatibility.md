# B-spline curve compatibility

`BSplineCurve.MakeCompatible(curves, knotTolerance)` returns a new
array of curves in input order. They have the same degree, active
domain, expanded knot vector, and rational form and can share one
B-spline basis. Each input remains available with its original
control net and parameterization.

The common degree is the highest supplied degree. When the active
domains differ, all curves are reparameterized to `[0, 1]`. When the
bounds are equal, the shared active interval is kept. Elevation and
knot refinement preserve the curve on its active interval in exact
arithmetic. Polynomial inputs receive unit weights when any of the
curves is rational. Unclamped inputs are clamped at their active bounds.
A full-multiplicity break is retained in the common basis. Curves that
are continuous there receive a duplicate of the shared control and its
weight, so the two pieces still meet at the same point.

The merge takes the maximum multiplicity across the matched curves.
The default snap distance is `1e-8` in units of the common domain.
Passing `null` selects one thousandth of the common domain width,
subject to a minimum of `1e-8`. The search measures distances from the
smallest knot of each group, protects neighboring distinct knots in
every contributing curve, and moves matched knots to their average.
Snapping can change the curve. Pass `0` to keep every distinct knot.
This explicit zero mode and tolerances below `1e-8` extend the native
tolerance floor. Very short spans can amplify double-precision
rounding in the control points when evaluating derivatives.

The C# operation adopts the NLib merge and preserves the order and
distinct knots of each input when matching them. The C++ class
wrapper also calls `FixupKnotVector` before and after compatibility to
spread or coalesce close knots within a curve. C# accepts validated
control nets and omits that implicit repair. C# also normalizes domain
bounds that differ by any representable amount, while NLib initially
checks them against an absolute `1e-12` distance.

## Verification

[`Should_match_the_spline_bases_of_two_circles`](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/MakeCompatibleTests.cs)
is the single TUnit counterpart to `TestSmMakeCurvesCompatible`. It
constructs the same radius-five and radius-three circles with centers
separated along Z, then checks the shared basis and both positions.

The replay also checks 144 generated sets of polynomial and rational
curves, clamping of raw active domains, exact knot union, full breaks,
and rejection of invalid inputs. It independently checks point and
first-derivative preservation, including both sides at interior knots
and the affine derivative factor when the domain changes.
