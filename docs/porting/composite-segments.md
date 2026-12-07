# Composite approximation and interval enclosures

`CompositeCurve3d.TryApproximateAsJoinedSpline` takes a positive model-space
tolerance and an optional positive-width composite interval. It clips each
included segment in its source domain, reuses exact parameter-preserving
conversions by default, and fits other segments through the
[spatial curve fitter](curve-approximation.md). It maps the results back
to composite parameters and joins them in traversal order. An empty chain,
failed fit, or rejected joint produces `false` and a null result.

`CompositeCurveApproximationResult` reports the maximum sampled child
deviation, the largest measured internal endpoint gap before snapping, and
the largest stored internal gap when supplied. The join applies its own
[gap tolerance](curve-joining.md). A closed composite's closing seam falls
outside those internal joint measurements. The segment budget applies to
each fitted leaf.

`CompositeCurve3d.GetEnclosure` returns a world-aligned box, an oriented
box, and a polar enclosure of tangent directions. It clips each source
segment, including reversed and nested segments. It encloses the clipped
control hulls and gathers control-edge directions in traversal order.
Jumps between segments contribute no tangent direction. A point interval
uses the composite's default evaluation side and has an empty polar box.
Signed homogeneous controls are subdivided until the projection can be
enclosed. A projection pole raises `ArithmeticException`. Children without
a supported control hull raise `NotSupportedException`.

## Verification

| Case | Observed behavior |
| --- | --- |
| Cut across shifted domains or reversed children | The legacy composite passes composite parameters to the child, losing geometry in three cuts. The managed result encloses the corresponding native child after local mapping. |
| Straight first-segment cut | The native oriented intervals retain their unbounded sentinels and the polar enclosure is unbounded. The managed oriented extent has the cut length and the polar box has one direction. |
| Hermite segments | The native direct Hermite box uses the full cubic control polygon. The managed result encloses clipped Bézier pieces and tightens two of the tested bounds. |
| Legacy fit status | Eight calls report success with a null native spline. The independently assembled native spline provides the comparison in those cases. |
| Reversed single-segment loop | The legacy approximation follows the source's forward direction. The managed approximation matches the native join with the reversal flag supplied. |
| Small gap | The legacy spline and the managed spline agree. The reported child, measured gap, and stored gap values are available separately in C#. |

This upstream revision has no dedicated `prog_test` entry point for these
two operations. The differential probe keeps the TUnit mappings unchanged.
