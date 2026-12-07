# Helix fitting

`BSplineCurve.FitHelix` fits a cubic helix starting on the positive X side
of the base of the axis, with height increasing along positive Z.
Equal radii yield a cylindrical helix. Different radii yield a conical
helix with radius linear in height. Fractional turns and both winding
directions are supported. `FitHelixSegment` places the same fit in a
`Frame3d` and supports a conical tip at either end.

Both functions return a `HelixFitStatus` and a curve on `[0, 1]` upon
success. Failure clears the output. The world-axis factory preserves the
native range checks for origin, extents, height, radii, turns, and tolerance.
The placed fit supports a zero radius at one end and treats radii below
`1e-7` as zero, following the native fitter. Both limit the span budget
to 994 and distinguish invalid input from a fit outside the tolerance.

The port uses a clamped cubic through uniformly spaced analytic helix
samples, with exact analytic derivative conditions at both ends. It seeds
the span count from the turn count, then doubles it while the midpoint
radial check requires refinement, up to the native budget. The shared
spline collocation solver uses a simple knot at each interior sample.
Axial control coordinates are set from the scaled Greville abscissae
to reproduce height as a linear function of the spline parameter before
placement.

The final check compares sampled spline points with the analytic helix
at the same local axial height. It measures the full three-dimensional
residual relative to the axis origin, preserving deviations that would
otherwise disappear when rounded to large world coordinates. The check
uses a dense grid with at least 24 samples per spline span.
