# Bounded spline-pair intersections

`BSplineCurve.IntersectCurve` accepts a second B-spline or NURBS, a
model-space tolerance, and optional closed subintervals. It reports
isolated position pairs, span-wise straight overlaps, and curved overlap
intervals in the original parameterizations.

```csharp
var intersections = first.IntersectCurve(second, tolerance: 1e-8);
foreach (var point in intersections.Points)
{
    var firstParameter = point.FirstParameter;
    var secondParameter = point.SecondParameter;
}
foreach (var range in intersections.CurvedOverlaps)
{
    var firstParameters = range.FirstParameters;
    var secondRunsBackward = range.SecondStartParameter > range.SecondEndParameter;
}
```

Each point carries both evaluated positions, knot sides, a model-space
distance, and the [local contact classification](curve-differential.md).
Distinct source positions at a full-multiplicity break can produce
different point results at the same parameter. A point interval fixes
that operand to one evaluation. Each overlap reports the first
parameter interval and the corresponding ordered pair of parameters on
the second spline. A decreasing pair preserves reversed traversal.
The distance tolerance has a local coordinate roundoff floor.

The search extracts bounded Bézier spans and visits overlapping hulls
with the [spatial traversal](global-solver.md). Straight-span pairs
use chord distances and invert the parameterization to recover original
parameters. A straight span against a curved span uses the projected
point solver to find the perpendicular stationary gaps and checks the
two line endpoints separately. Curved-span pairs subdivide their hulls,
reject by chord distance and control polygon deviation, and refine
surviving pairs with the [multidimensional local solver](local-solver-nd.md).
The estimator checks local minimum gaps and both sides of continuous
span boundaries. Common-signed tangent cones can isolate a transverse
crossing. Near parallel tangents, it removes the redundant tangential
component from the gap-gradient test. This distinguishes a local minimum
from nearby samples whose gap continues decreasing toward a shared end.

For an ordinary curved tangency, a local solve matches the projected
positions and slopes in the relative curvature plane. If the curvature
and central gap indicate two nearby crossings, the algorithm starts
two model-space refinements on opposite sides. A pair is merged only
within its numerical resolution in both parameters and positions.
That resolution accounts for the crossing angle and relative curvature.
It is independent of the user-supplied contact tolerance. A coincident
query endpoint takes precedence over an indistinguishable interior
candidate. Closed-seam parameter pairs remain distinct.

## Curved coincidence

Adjacent curved intervals join when their endpoints match on both
operands, their traces are continuous, and their traversal direction is
consistent. The isolated-contact search continues in the uncovered
parameter cells. A tangential candidate that rounds to the same paired
range endpoint is represented by the interval.

## Bounded self-intersection

The search reuses the spatial tree and pair solver. Projected stationary
parameters split turning spans, with further subdivision where the
control edges can turn far enough to allow a minimum gap within one span.
A continuous pair of neighboring spans with a shared acute tangent cone
can only converge to its join. That join is one source parameter.
Ordered comparisons preserve distinct parameters at a closed seam and
at crossings across full-multiplicity breaks. Isolated contacts are
filtered against the original overlap spans before joining ranges, so
distinct seam pairs can coexist with repeated curved traversals.
