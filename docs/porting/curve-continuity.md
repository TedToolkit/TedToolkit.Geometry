# Curve continuity and checked curve factories

`CurveContinuity.Evaluate(curve, parameter)` compares the right and
left limits of an `ICurve3d` at a parameter. At a domain endpoint, both
evaluations use the in-domain piece. The overload with two curves
accepts a parameter and side for each evaluation, so it can compare
different curves or the two ends of a closed curve. It returns the
parametric and geometric orders along with both derivative jets.
The API takes angular tolerances in radians.

`BSplineCurve`, `Line3d`, `LineSegment3d`, `Circle3d`,
`CircularArc3d`, `Ellipse3d`, and `EllipticalArc3d` implement the
evaluation interface. Circles, circular arcs, and full ellipses use
angles. Segments and elliptical arcs are evaluated on `[0, 1]`, and
unbounded lines accept any finite parameter. Spline evaluations use
the selected knot side.
The dispatcher validates the curve, parameter, side, and tolerance
before evaluating. An exception from either one-sided evaluation
propagates to the caller. Invalid query inputs are argument exceptions.
The classifier and its tolerance choices are described in
[curve differential geometry](curve-differential.md).

## Circle construction

`Circle3d.TryCreate(center, radius, out circle)` and
`BSplineCurve.TryCreateCircle(center, radius, out curve)` follow the
two `SmApiCreateCircle` overloads for regular circles parallel to the
world XY plane. The center and four XY extents must lie within
`[-1e18, 1e18]`. The center also follows SMLib's undefined-coordinate
check. The radius must exceed `1e-12`, and each extent must be
distinguishable from the center in double precision. A rejected
input returns false and clears the output to its default or null.
The placed-circle constructor remains available for zero-radius
point geometry and other finite coordinate ranges.
