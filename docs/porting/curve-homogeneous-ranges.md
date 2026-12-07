# Homogeneous extraction and degree elevation

`HomogeneousBSplineCurve.Extract(interval)` returns a subcurve on the
supplied interval in the original parameterization. Both cut endpoints
are clamped. The lower endpoint uses the right-hand value and the upper
endpoint uses the left-hand value. A full break inside the interval
retains both independent controls. A cut can retain a zero weight with
a nonzero numerator.

`HomogeneousBSplineCurve.ElevateDegree(targetDegree)` raises the degree
and preserves the active interval. A positive elevation clamps any
unclamped bounds and increases each retained knot multiplicity by the
degree increment. Separate sections at full breaks retain their
independent endpoint controls. A degree-zero span becomes a constant
span of the requested degree. Requesting the current degree returns
the input instance.

Both spline types share endpoint knot layout, blossom evaluation, and
the Bézier elevation and join reconciliation algorithms. The
homogeneous path uses separate binary exponents for the four components
throughout the blends. The resulting controls are rounded to double.
Close to a pole, a small change in weight can produce a large change
after Cartesian projection. A mathematically zero denominator can
round to a nonzero value after elevation.

## Verification

The two original trim steps extend the
[existing `my_test_curve_interface` TUnit method](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/CurveInterfaceTests.cs).
Standalone elevation is checked by differential comparison.

| Cases with different results | Observed behavior |
| --- | --- |
| Two extractions ending at an unclamped active upper bound | The pinned routine uses the original outer control `(3, 1, 0)`. Managed extraction uses the actual one-sided value `(2.5, 0, 0)`. |
| Five elevation cases with unclamped bounds, full breaks, or degree zero | Pinned knot validation rejects these nets, including an unclamped zero-increment request. Managed elevation processes the active sections, and a zero increment returns the source. |
| Elevation to degree 18 | The pinned degree limit is 17. Managed elevation supports higher degrees within its array and finite-coordinate bounds. |

The isolated double pole and the same pole in a net with a full break
have a managed weight residual of at most `9.03e-17` after elevation
from degree two to five. The exact elevated weights include fractions
that binary64 cannot store. The replay compares raw values there and
compares Cartesian jets away from those poles. It also checks clamping
an unclamped endpoint whose weight cancels to zero, elevation to degree
128, maximum-magnitude cancellation, and 96 generated edit sequences.
The existing Cartesian extraction, elevation, and both continuation
probes also pass.
