# Projected point queries

`BSplineCurve.SolveProjectedPoint` searches for the closest or farthest
point after orthogonally projecting the spline and the target to a plane.
Supply a `PlaneProjection3d.Parallel` projection with a finite origin and
nonzero finite normal. The search normalizes the direction. Translating
the plane or moving the target along its normal preserves the distance
objective.

```csharp
var projection = PlaneProjection3d.Parallel(new Point3d(0, 0, 0), new Vector3d(0, 0, 1));
var closest = curve.SolveProjectedPoint(new Point3d(2, 3, 20), projection);
var farthest = curve.SolveProjectedPoint(new Point3d(2, 3, 20), projection,
    new CurvePointSearchOptions(CurvePointQuery.Farthest, DistanceTolerance: 1e-8));
```

The query reuses the [spline point-query result](spline-point-queries.md)
and preserves the original parameter, knot side and 3D point. `Distance`
is the separation measured in the projection plane. `DistanceLimit`
and `DistanceTolerance` use those same units. A flat projected objective
can return an interval, including when a whole span projects to one point.
Distinct spatial limits at a position break retain their own results even
when their projections coincide.
Use [projected tangent queries](projected-tangents.md) to find tangent lines
through a projected target.
[Planar directed point queries](directed-point-queries.md) constrain the
distance search to a line through the projected target.

Crossing each displacement with the normalized plane normal produces a
rotated in-plane displacement of the same length. The solver uses these
vectors in the existing Bézier stationarity and endpoint search. Projecting
the low bits of a displacement separately preserves transverse coordinates
when a large difference along the viewing direction dominates subtraction.
