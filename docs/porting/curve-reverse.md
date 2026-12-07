# Unclamped B-splines and curve reversal

| SMLib operation | Managed API |
| --- | --- |
| Construct a curve from raw knots and homogeneous controls | `BSplineCurve.CreateUnclamped` with expanded knots, Cartesian controls, and optional rational weights |
| `SmBSplineCurve::Evaluate` with the native span flag | `EvaluateWithDerivative(parameter, SplineKnotSide)` |
| `SmBSplineCurve::ReverseParameterization`, `N_CrvReverse` | `Reverse()` and `Reverse(ParameterInterval)` |
| Insert or remove an interior knot on a raw unclamped net | `InsertKnot`, `InsertKnots`, and `RemoveKnot` within the active domain |

The public constructor requires both ends to be clamped. The factory
accepts an endpoint with a different knot multiplicity, including a curve
clamped at only one end. The degree `p`, control-point count `count`, and
expanded knots `U` define the inclusive active domain `[U[p], U[count]]`.
`IsClamped` reports whether both ends have multiplicity `p + 1`. The edge
spans used at each active endpoint have positive width, including when the
endpoint is repeated. Count-based insertion distributes over the active
knots only.

Reversal reverses the control points and weights and maps the full knot
vector by `u -> U[0] + U[^1] - u`. On an unclamped curve, the active
interval can move. The interval overload reflects both of its input
endpoints by the same map. Exact outer knots are preserved, and the
managed arithmetic avoids an overflowing endpoint sum and retains
rounding residuals. Reversal rejects a mapping that would merge distinct
knots after rounding.

At an interior knot, the default derivative uses the right span. The
explicit overload accepts either side. Reversal flips the first derivative
when evaluated from the corresponding opposite side. At an active endpoint
both choices use the in-domain span.
[Curve splitting](curve-split.md) covers raw control nets with interior
breaks and one-sided position evaluation.
