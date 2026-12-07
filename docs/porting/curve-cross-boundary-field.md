# Cross-boundary fields from endpoint data

`BSplineSurface.CreateCrossBoundaryDerivativeCurve` builds a spline
of transverse vectors from a boundary curve, two surface normal
directions, and the two prescribed endpoint vectors.

```csharp
var field = BSplineSurface.CreateCrossBoundaryDerivativeCurve(
    boundary, startNormal, endNormal, startPartial, endPartial);
var vectorCoordinates = field.Evaluate(parameter);
```

At each end, the cross product of the normal and boundary tangent
defines a transverse unit direction. The field adds the boundary
derivative multiplied by a linear scalar function to the interpolated
transverse direction multiplied by a second linear scalar function.
Both scalar functions are derived from the supplied endpoint vectors.
The result interpolates those vectors. For an out-of-plane endpoint
vector, the interior blend uses the native skew-line midpoint rule.
