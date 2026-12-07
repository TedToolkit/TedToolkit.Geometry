# Curve joining

`BSplineCurve.Join` assembles an ordered span of `BSplineJoinSegment` values.
Each value carries a source curve and whether to traverse it in reverse. The
operation clamps active endpoints, elevates the curves to the largest degree,
and translates the later knot vectors to the preceding endpoint. It uses a
single shared control and a knot of multiplicity equal to the resulting
degree at each join. Internal break knots retain their one-sided positions.
When a rational curve participates, homogeneous scales are matched at the
shared weights and polynomial segments receive constant weights.

The chain uses the pinned coordinate-scaled gap tolerance, `0.001 * (1 + max|P|)`,
where `P` is the last accepted control position. The earlier endpoint is the
shared Cartesian control when a small gap is accepted. The operation returns
null when a gap exceeds that tolerance.

`BSplineCurve.JoinWith` selects the ends with `CurveEnd`. It prepends or
appends the other curve so the receiver keeps its traversal direction. Its
endpoint test uses the supplied absolute tolerance or 0.001 times the sum
of the two ten-chord length estimates. A straight contiguous pair can
collapse to a degree-one segment on `[0, 1]`. The spline path uses the chain
gap check after the pair check.

`Line3d.JoinWith` extends a finite interval along the receiver's supporting
line. The caller specifies each end in the corresponding line's
parameterization. The returned interval preserves the receiver's origin,
direction, and parameter speed.
