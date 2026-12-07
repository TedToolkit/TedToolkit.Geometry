# B-spline curve knot removal

| SMLib symbol | Managed API |
| --- | --- |
| `SmBSplineCurve::RemoveOneKnot`, `N_CrvRemoveKnot` | `BSplineCurve.RemoveKnot(parameter, tolerance, count)` |
| `N_BasisFindGlobalMax`, `N_BasisIDerivs` | Internal basis maximum search and derivative recurrence |

`RemoveKnot` accepts the exact value of a knot inside the active domain of a
polynomial or rational curve. It returns the resulting curve and the number
of copies removed. A zero request, a missing knot, or rejection of the first
copy returns the original instance. A request cannot remove more copies than
the knot's existing multiplicity. The source curve is immutable.

Each attempt recovers control points inward from the two sides of the knot,
then checks the discrepancy where the two recurrences meet. The pinned
algorithm weights this discrepancy by local basis maxima. When the maximum
search fails, one bounds the contribution of the basis function. The
specified tolerance is applied to the local deviation estimate for each
removal. A request for multiple copies may succeed in part. Rational curves
use a homogeneous residual scaled by the minimum weight, corresponding to
the pinned tolerance formula with `pmax` set to zero.

The managed recurrence uses a common power-of-two weight scale. It accepts
finite positive weights that yield finite Cartesian controls. If a candidate
cannot be represented, the method returns the last accepted curve. The
pinned native removal instead checks recovered weights against the limits
`0.001` and `100`. In the `projective-weight` fixture, the managed curve
recovers a weight of `120`, while the native curve retains the knot. Both
results evaluate to the same points and first derivatives.
