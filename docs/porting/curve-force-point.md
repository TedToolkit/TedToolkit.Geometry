# Local point interpolation

`BSplineCurve.ForceThroughPoint` returns a curve, a change flag, and the
parameter and knot side used for the edit. A fixed parameter takes
precedence over a seed and clamps to the active domain. Without a fixed
parameter, the method drops the target onto the curve. The seed requests
a local branch, with a global fallback if the local search fails. A
global search with an interval of equally close points selects the
lowest parameter. At a full knot break, each side can be edited
independently.

For a displacement `delta` at the selected parameter and side, the
control with basis coefficient `b[i]` moves by
`delta * b[i] / sum(b[j]^2)`. Using the rational basis coefficients
for a NURBS minimizes the sum of squared Cartesian control displacements
with the weights held fixed. Controls with zero basis coefficients are
untouched. The degree and knot vector stay fixed. A coincident target or
a distance strictly below the supplied tolerance returns the original
curve.
