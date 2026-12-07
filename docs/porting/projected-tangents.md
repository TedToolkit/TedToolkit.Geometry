# Projected tangent queries

`BSplineCurve.FindProjectedTangents` finds parameters where the tangent
line to the orthogonally projected spline passes through the projected
target. It accepts polynomial and positive-weight rational splines and a
finite `PlaneProjection3d.Parallel` plane with a nonzero normal. The search
normalizes the plane normal and can be limited to a closed source parameter
interval.

```csharp
var plane = PlaneProjection3d.Parallel(new Point3d(0, 0, 0), new Vector3d(0, 0, 1));
var tangents = curve.FindProjectedTangents(new Point3d(2, 0, 5), plane,
    distanceTolerance: 1e-8, interval: new ParameterInterval(0, 1));
```

Each result gives the original parameter interval, the spatial point at its
start, a unit tangent direction in the projection plane, the source knot
side, and the in-plane point-to-line distance at its start. A regular
contact at the projected target is a solution. Results are ordered by
parameter. `singleResult` returns the smallest residual, with ties resolved
in parameter order.

A span whose projected points share the same tangent line can return a
range. Distinct lines at corners and distinct spatial limits at position
breaks keep separate results. For an isolated stationary point, the first
nonzero one-sided projected derivative determines the limiting direction.
A span that projects to a point contributes no tangent. The distance
tolerance verifies the residual of a candidate algebraic root or range.

For world position `C(t)`, target `P`, and projection normal `N`, the
condition is `((C(t) - P) × C'(t)) · N = 0`. The solver reuses the projected
displacement metric, Bézier span refinement, and Bernstein root isolation
from the [projected point search](projected-point-queries.md). Positive
weights allow the determinant to be formed in homogeneous coordinates.
Projected direction and geometric residual checks validate the isolated
roots, including multiple roots where the projected curve meets the target.
