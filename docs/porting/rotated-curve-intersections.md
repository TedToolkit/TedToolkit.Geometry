# Rotated-plane curve intersections

```csharp
var projection = PlaneProjection3d.Rotation(
    new Point3d(0, 0, 0), new Vector3d(0, 0, 1), new Vector3d(1, 0, 0));
var intersections = first.IntersectProjectedCurve(second, projection, tolerance: 1e-7);
```

The projection is affine and preserves the degree, knots, and rational
weights of the projected splines. The plane normal is the cross product
of its two axes. The orthogonal intersection search can therefore build
its spatial tree from the projected control hulls. Contacts and ranges
preserve the original curve parameters, 3D points, and knot sides. The
tolerance and reported gap use the plane's distance units.
