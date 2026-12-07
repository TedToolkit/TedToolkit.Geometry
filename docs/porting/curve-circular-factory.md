# Circular B-splines

`Circle3d.ToBSplineCurve()` creates a full turn starting from the frame's
positive X direction and advancing toward Y. `CircularArc3d.ToBSplineCurve()`
uses the arc's ordered angular bounds in radians. The result is an immutable,
clamped, double-precision rational `BSplineCurve`. Valid spline parameters
are dimensionless. Use the returned domain when evaluating positions or
derivatives.

`Circle3d.TryCreate` and `BSplineCurve.TryCreateCircle` apply the
regular-circle bounds from the [checked factory port](curve-continuity.md).
The placed-circle constructor supports a zero-radius point.

| `CircularSplineDegree` | Geometry and parameterization |
| --- | --- |
| `Quadratic` (default) | One to four equal-sweep Bézier spans with double interior knots on `[0, 1]`. The middle control is the endpoint tangent intersection and its weight is the cosine of half the span angle. |
| `Quartic` | One to three equal-sweep Bézier spans with quadruple interior knots on `[0, 1]`. A symmetric rational parameter map puts the angular quarter points at the quarter parameters of each span. |
| `Quintic` | A single rational Bézier span. For an arc, the full-turn control net is rotated about the axis, then extracted on the two parameters found by a bracketed angular solve. Its domain is that subinterval of `[0, 1]`. |

To cross the angular seam, pass an increasing interval such as
`[7π/4, 13π/6]`. A full turn closes the managed control polygon exactly.
The C# conversion preserves the analytic arc's specified sweep. A zero
sweep or a zero-radius circle produces a constant curve. The pinned degree
API wraps reversed bounds and treats equal bounds as a full turn. It may
also snap nearly full sweeps closed with the default `0.01°` tolerance.
The native dimension-two projection is tracked with the planar spline
representation in Batch 03. The managed API constructs in the supplied
3D frame.
