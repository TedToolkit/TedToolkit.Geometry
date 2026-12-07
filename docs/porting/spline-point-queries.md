# B-spline point queries

`SolvePoint` accepts polynomial and positive-weight rational B-splines.
It supports closest and farthest points, normal points, tolerance-qualified
intersections, and points or ranges at a prescribed distance. Pass a
closed subinterval to restrict the search. Search parameters and returned
parameters use the original spline domain, including unclamped splines.

```csharp
var points = curve.SolvePoint(
    new Point3d(0, 1, 0),
    new CurvePointSearchOptions(CurvePointQuery.AtDistance, DistanceTolerance: 1e-8)
    {
        TargetDistance = 2,
    });
```

Each result gives the point, distance in model units, and original parameter
interval. A range represents a constant distance. At a continuous knot,
point solutions share one parameter. A stationary point can use just one
side at a corner. At a position break, the left and right limits can both
appear at one parameter, in that order. The `Side` property identifies the
limit used to compute the result. A search ending on a break uses the left
limit there. A search starting there uses the right limit.

The search isolates Bézier spans using knot refinement. For a rational
span, its homogeneous numerator `P` represents the weighted displacement
from the target and `W` is the weight polynomial. The sign of
`P · (P' W - P W')` determines whether distance grows or shrinks.
Bernstein product coefficients and derivative roots isolate stationary
parameters, including multiple roots. The solver tests signs across a
continuous knot and tests each side separately at a break. For prescribed
distance, it brackets crossings on monotonically changing intervals and
also checks for contact at a stationary point. Tolerance-qualified
boundaries and stationary points can be returned where a span has no
adjacent exact crossing. The working coefficients use scaled coordinates
and weights. Numerical resolution limits root separation.
