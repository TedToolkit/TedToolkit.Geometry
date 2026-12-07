# Elliptical arcs

`new EllipticalArc3d(ellipse, startAngleRadians, sweepRadians)` takes
angles in the scaled frame of the ellipse. The local point at angle
`t` is `(a cos(t), b sin(t))` for X and Y semiaxes `a` and `b`.
`EllipticalArc3d.FromPolarAngles(ellipse, startAngleRadians, sweepRadians)`
takes geometric rays in the unscaled local plane. It maps both rays into
the scaled frame, keeping the Cartesian unit directions to retain the
small components of highly eccentric ellipses.

Both constructors take a signed sweep of at most one turn. A positive
sweep advances from X toward Y, a negative sweep reverses direction,
and zero is a point. An explicit sweep of `2π` or `-2π` makes a full turn.
For example, start at `7π/4` with sweep `5π/12` to advance through the seam
to `π/6`. The analytic domain is `[0, 1]` with parameter proportional
to the **ellipse parameter angle**. `EvaluateJet` returns derivatives
through order three with respect to that fraction.

`ToBSplineCurve` scales a rotated unit-circle control net before applying
the world frame. The quadratic and quartic representations use the unit
interval. A partial quintic uses the retained parameter interval of a
single full-turn quintic. The optional `fullTurnToleranceRadians` extends
a nonzero sweep to a full turn when the remaining angle is strictly
below the tolerance. This conversion keeps the start point and builds
an exact rational ellipse. The analytic arc keeps its original sweep.
