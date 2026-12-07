# Knot interval distribution and Greville abscissae

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_InsertKnotsIntoKnotVector` | `SplineKnots.TryDistributeInsertions` |
| `smgu_GetGrevilleAbscissa` | `SplineKnots.TryGetGrevilleAbscissa` |

## Distributing new knots

The input knots must be finite and nondecreasing. The requested interval must
lie inside the knot range. Existing knots split the interval into spans, with
each distinct knot contributing one boundary even when the input is expanded
by multiplicity. Eligible interval endpoints consume the insertion budget
first, in increasing order. The native boundary margin is one fiftieth of
the adjacent interval at an end knot and one hundredth of the neighboring
knot range at an interior knot. An interval endpoint within that margin
of an adjacent existing knot is omitted from the insertion list.

The remaining budget is apportioned by span length, as in the pinned
distribution. Each span is provisionally assigned
`floor(relativeLength * remaining + 1.01)` knots. Surplus assignments are
removed from the densest spans first, with stable tie order. The resulting
parameters divide the spans evenly. Each span is capped by the number of
distinct floating-point values it can represent. When a cap creates a
shortage, remaining capacity is filled starting with the least dense spans.
If rounding would create a duplicate, the candidate is moved to a distinct
representable value while reserving room for the rest of its span.

The native scan can skip the first interior knot after inserting a lower
endpoint. It can also overlook the upper endpoint when both bounds fall
inside one span, or insert both bounds for a one-knot budget. A nearby
original knot can extend its first span beyond the requested interval. The
managed distribution keeps the true interval endpoints as anchors and
separates the decisions to insert them from the interior span calculation.
Success returns exactly the requested count, with each value inside the
interval and distinct from existing knots and other insertions. Infeasible
requests return an empty result. A zero budget succeeds with an empty result.

## Greville abscissae

For degree `p > 0` and index `i`, the result is the average of the expanded
knots `i + 1` through `i + p`, including repetitions. The standalone API
checks that the window fits and contains finite nondecreasing values.
`BSplineCurve.GetGrevilleAbscissa` and `BSplineSurface.GetGrevilleCoordinates`
read the existing knot sequences and validate against the curve control
polygon or surface control grid.

The managed average uses exponent scaling and compensated summation. A
representable mean can survive an overflowing unscaled sum, and a small
term can survive cancellation between large opposing values. The native
probe records when an otherwise successful native call returns a non-finite
parameter, including its degree-zero case.

## Differential verification

The pinned corpus has no dedicated executable entry for these two
standalone utilities. Batch 03 owns knot operations that update control nets and
aggregate regression entries such as `TestSmRemoveOneKnotLargeRange`, which
inserts and then removes a knot while checking curve shape.
