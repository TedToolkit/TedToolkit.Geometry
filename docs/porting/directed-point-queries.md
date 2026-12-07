# Planar directed point queries

`BSplineCurve.SolveDirectedPoint` finds distance extrema where the
orthogonally projected B-spline intersects the line through the projected
target. Supply a `PlaneProjection3d.Parallel` plane and a finite direction
with a nonzero in-plane component. The search projects and normalizes
that direction. The line extends on both sides of the target.

```csharp
var plane = PlaneProjection3d.Parallel(new Point3d(0, 0, 0), new Vector3d(0, 0, 1));
var results = curve.SolveDirectedPoint(new Point3d(0, 0, 8), plane, new Vector3d(1, 0, 0),
    new DirectedPointSearchOptions(DirectedPointQuery.SignedMinimum, DistanceTolerance: 1e-8));
```

| Mode | Objective | Optional distance limit |
| --- | --- | --- |
| `Closest` | Smallest absolute longitudinal distance | Upper bound on absolute distance |
| `Farthest` | Largest absolute longitudinal distance | Lower bound on absolute distance |
| `SignedMinimum` | Smallest signed longitudinal distance | Upper bound on signed distance, which may be negative |

The signed distance is positive along the direction from the target and
negative behind it. Reversing the direction flips the sign and preserves
the unsigned objectives. Each result carries the original spatial point,
source interval, first knot side, signed and absolute distance, and
the in-plane transverse residual. Results follow source parameter order.
The tolerance checks the transverse residual, distance limits, and
equivalent objective values. `SingleResult` keeps the best objective
value, breaking exact ties in source parameter order.

The solver uses the [projected displacement metric](projected-point-queries.md)
to form a transverse polynomial on each Bézier span. On a rational span it
isolates the numerator's zeros because the weights are positive. Repeated
roots can represent a touch without a crossing. Where an entire span lies
on the line, the solver evaluates longitudinal stationary points and
endpoints, plus crossings of the target for the absolute minimum. A
constant-distance span can return an interval. Adjacent intervals join
across continuous knots, while different spatial limits at an interior
break keep separate results.
