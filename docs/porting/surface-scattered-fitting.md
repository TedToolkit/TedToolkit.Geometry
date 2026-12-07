# Scattered point surface fitting

`BSplineSurface.ApproximateScatteredPoints` builds a clamped, polynomial
tensor-product spline from scattered 3D points and requested control counts
and degrees. Call `ParameterizeScatteredPoints` to get UV coordinates in
input order, control the projection plane or rectangle, or reuse coordinates
when comparing fits.

```csharp
var surface = BSplineSurface.ApproximateScatteredPoints(points,
    controlCountU: 6, controlCountV: 6, degreeU: 3, degreeV: 3);
```
