# Homogeneous knot removal and degree reduction

`HomogeneousBSplineCurve.RemoveKnot(parameter, tolerance, count)` attempts
to remove up to `count` copies of a single interior knot. The tuple
contains the curve and number of copies removed. A missing knot or a
declined first removal returns the original instance with a count of zero.

`HomogeneousBSplineCurve.ReduceDegree(tolerance, asFarAsPossible)` returns
the curve and number of degrees removed. Each accepted step clamps the
active endpoints, drops the degree and each active knot multiplicity by
one, and retains any full breaks as independent spans. Repeated mode
attempts further reductions down to degree one while the tolerance is
positive. Both operations preserve the parameter interval.

The homogeneous path checks each candidate against the original curve at
corresponding parameters and on both sides of each break. For homogeneous
numerators `A` and `B` and weights `Wa` and `Wb`, it bounds the Cartesian
difference `(A Wb - B Wa) / (Wa Wb)` using Bernstein controls on shared
spans. It subdivides spans where the denominator sign or the deviation is
inconclusive. If the floating-point check cannot establish the deviation
bound or compatibility at a pole, the operation returns the last accepted
curve. Approximate edits constrain position. Derivatives can change.
