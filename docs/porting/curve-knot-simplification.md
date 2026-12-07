# Curve knot simplification

`BSplineCurve.RemoveKnots` removes interior knot copies and returns the
resulting curve and the number removed. The degree and active domain are
preserved. A changed unclamped curve is clamped at its active endpoints.
The default model-space tolerance is `5e-6`, matching the pinned free-standing
curve approximation tolerance.

Set `derivativeOrder` to preserve the derivatives through that order at the
start, end, or both. The selected endpoint controls and knots are protected
by the native index rules. Zero preserves the endpoint positions. Use
[`RemoveKnot`](curve-knot-removal.md) to request copies of a specific knot.

The removal recurrence recovers controls inward from both sides and ranks
candidates by their homogeneous residual. Each candidate is compared with the
original input on common Bézier spans. The norm of each Cartesian difference
is bounded by its control hull. Rational spans use the product of the two
positive weight denominators. Subdivision tightens a bound as needed, and an
unverified candidate retains its knot. This applies the tolerance to the
entire simplification at corresponding parameters.
