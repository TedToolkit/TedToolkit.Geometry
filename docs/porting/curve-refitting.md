# Refitting after knot removal

`BSplineCurve.RefitAfterKnotRemoval` samples the original curve and uses
`RemoveKnots` to select a reduced spline. The knot tolerance bounds the
reduction at corresponding parameters. The subsequent fit reprojects the
samples and reduces their squared geometric distance to the curve.

Sampling starts at degree plus two samples per active knot slot. The native
schedule reduces the density for large curves and raises it for small ones.
An estimate below 30 returns the original curve. Longer inputs support
degrees one through three, including rational curves. The fit preserves both
one-sided samples at spatial breaks.

The solver keeps the reduced spline's domain, degree, weights, endpoint
positions, and endpoint tangent directions. It uses a curvature-dependent
squared-distance model and damped updates. The adjacent endpoint controls
move along their tangent lines during the solve. Nonrational cubics also use
the native beta fairing stencil. The fit retains the best sampled geometric
error among its iterates and keeps an already accurate seed.
