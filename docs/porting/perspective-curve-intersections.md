# Perspective projected curve intersections

```csharp
var projection = PlaneProjection3d.Perspective(
    new Point3d(0, 0, 0), new Vector3d(0, 0, 1), new Point3d(0, 0, 5));
var intersections = first.IntersectProjectedCurve(second, projection, tolerance: 1e-7);
```

The solver projects each clipped control net into plane coordinates
with perspective weights and the original knot values. A same-sign
weight net converts directly to a Cartesian NURBS. Mixed Bernstein net
weights are subdivided to bound the denominator over the active
interval. Finite spans on either side of the eye plane are supported.
A closed interval containing a pole or an undefined projection
raises `ArithmeticException`. Search of unbounded branches across
such parameters remains open in the porting plan.
