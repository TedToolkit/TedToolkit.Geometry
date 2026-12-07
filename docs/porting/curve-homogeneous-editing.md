# Homogeneous curve editing

`HomogeneousBSplineCurve` edits the weighted XYZ coordinates and weight
together. The knot traversal is shared with `BSplineCurve`. Each type
keeps arithmetic suited to its control representation.

| Operation | Result |
| --- | --- |
| `InsertKnot(parameter, count)` | Inserts copies of one knot strictly inside the active domain, to a resulting multiplicity of at most the degree. |
| `InsertKnots(parameters)` | Sorts and inserts the requested parameters. Full multiplicity is allowed. A degree-zero net may be refined into more constant spans. |
| `InsertKnots(count, interval)` | Selects exactly the requested number of distinct knots in the interval using the shared knot distribution. |
| `Split(parameter, snapTolerance)` | Returns a left and a right piece with clamped cut endpoints. An existing full knot keeps the two one-sided endpoint controls independent. |
| `Reverse()` and `Reverse(interval)` | Reverse the controls and reflect the full knot vector and optional interval about the midpoint of the outer knots. |

Refinement and splitting keep the original parameter coordinates.
Reversal swaps the evaluation side at a knot and reverses odd-order
derivatives. The operations preserve the homogeneous spline, with the
usual rounding of double-precision controls. A new cut can carry a
nonzero numerator with zero weight. Cartesian evaluation can be
ill-conditioned close to a pole even when the homogeneous value
changes by only a rounding unit.

## Verification

The existing TUnit methods extend the checks from
[`my_test_bsplinecurve_nlib`](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/KnotSimplificationTests.cs),
[`TestSmNLibSplitAtFullMultiplicityKnot`](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/SplitTests.cs),
and [`TestSmReverseUnclampedCurve`](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/ReverseTests.cs).

| Cases with different results | Observed behavior |
| --- | --- |
| One distributed knot on `[1, 8]` | Native insertion adds both interval bounds. The managed curve adds one knot at `1`. |
| Three distributed knots on `[1, 8]` | The native curve inserts `1, 3.5, 8`. The managed curve inserts `1, 4.5, 8`. Both preserve the parameterized spline. |
| Exact split at `0.5000001` | Native split snaps to the existing full knot at `0.5`. The managed default keeps the supplied value. Passing the native tolerance gives the snapped split. The replay checks derivatives in local coordinates on the short span and raw homogeneous values close to the double pole. |
| Reversal with an overflowing outer-knot sum | Native reversal produces nonfinite interior knots. The managed reflection keeps the knots finite and preserves the reversed curve. |

The replay includes 96 generated edit sequences through degree eight,
along with maximum-magnitude cancellation, zero-edit identity, and
rejection of invalid multiplicities and active endpoint edits.
