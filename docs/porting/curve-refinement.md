# B-spline curve knot insertion

| SMLib symbol | Managed API |
| --- | --- |
| `SmBSplineCurve::InsertKnots(SmTArray<double>&)`, `SmBSplineCurve::RefineCurve` | `BSplineCurve.InsertKnots(ReadOnlySpan<double>)` |
| `N_CrvRefine` with repeated copies of one parameter | `BSplineCurve.InsertKnot(parameter, count)` |
| `SmBSplineCurve::InsertKnots(int, SmExtent1d*)` | `BSplineCurve.InsertKnots(count, interval)` |
| `SmBSplineCurve::GetKnotsAll`, `GetControlPolygon` | `BSplineCurve.Knots`, `ControlPoints`, and `Weights` |

Insertion returns an immutable curve of the same degree and domain with the
same position and derivatives at the same parameters. The expanded knot
vector and the control polygon each grow by the number of insertions. The
algorithm traverses the sorted insertion sequence right to left, copies the
unaffected controls, and blends the controls around each insertion. Rational
blends use scaled products of weights and knot distances, with Cartesian
control points and separate positive weights in the result.

Explicit insertions may be supplied in any order. Values must be strictly
inside the active domain, and total interior multiplicity is capped at the
degree. Repeated explicit values increase multiplicity. Distribution selects
distinct new values with the [knot distribution helper](spline-knots.md). On
success it inserts exactly the requested count. A zero count or empty list
returns the original instance.

## Differential verification

On the interval `[1, 8]` with distinct original knots `[0, 3, 6, 10]`,
the native count overload inserts both bounds for a request of one. The
managed path inserts only `1`. The probe checks the two layouts and confirms
that both refinements preserve the same parameterized curve.

The managed replay also verifies invalid requests, zero-count identity, an
insertable value one ULP from an endpoint, a rational blend whose homogeneous
products would overflow, and 160 deterministic generated cases through
degree eight.

The pinned suite exercises insertion inside larger entries.
`TestSmRemoveOneKnotLargeRange` is covered by the
[curve knot removal migration](curve-knot-removal.md).
`my_test_bsplinecurve_nlib` has one aggregate TUnit owner, including the
[migrated insertion, refinement, and removal checks](curve-knot-simplification.md).
`TestSmFaceAreaTinyTrimSpans` belongs to trimmed face area. Curve insertion by geometric
distance depends on arc-length estimation. The
[unclamped curve probe](curve-reverse.md) exercises insertion on raw knot
vectors. U/V surface refinement and periodic curve edits have their own
porting slices.
