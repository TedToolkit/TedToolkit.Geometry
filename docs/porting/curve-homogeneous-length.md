# Homogeneous curve arc length

`HomogeneousBSplineCurve.GetArcLength(interval, relativeTolerance)` measures
the distance traced over an active parameter interval. A null interval
uses the whole curve. A zero-width interval returns zero. At a full knot
break it measures the two pieces independently and excludes the positional
jump. A cut at a knot uses the side inside the measured interval.

Subdivision establishes one sign for the denominator's Bernstein controls
and limits the weight spread before quadrature. This handles ordinary signed
and zero-weight control nets and steep parameterizations near a small
weight. A zero evaluated denominator, including a common zero with the
numerator, is an undefined projection. A nonempty interval touching such
a point on the included side throws `ArithmeticException`. The same error
is used when subdivision cannot certify the denominator in the available
precision or when the length exceeds the finite double range.
