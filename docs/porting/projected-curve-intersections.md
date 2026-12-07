# Orthogonal projected curve intersections

```csharp
var plane = PlaneProjection3d.Parallel(new Point3d(0, 0, 0), new Vector3d(0, 0, 1));
var pair = first.IntersectProjectedCurve(second, plane, tolerance: 1e-7);
var self = first.IntersectProjectedSelf(plane);
```

`Points` gives isolated crossings, tangencies, and degenerate contacts.
`Overlaps` gives paired bounds on a linear or curved correspondence,
including a reversed second traversal. At a full knot, the solver
preserves distinct spatial limits even when their images coincide.
A `CollapsedPoint` overlap represents the Cartesian product of two
parameter intervals. One interval can be point-sized. A self-intersection
uses the part of each overlap where the first parameter precedes the second.

Projected control points are normalized before the bounded intersection
search. A numerical roundoff floor applies even at zero requested tolerance.
Reported spatial witnesses come from the original spline at the
returned parameter and knot side.
