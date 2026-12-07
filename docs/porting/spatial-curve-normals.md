# Spatial common normals

```csharp
var normals = first.FindCommonNormals(second,
    interval: new ParameterInterval(0.2, 0.8),
    otherInterval: new ParameterInterval(0.1, 0.9));
```

Each connector is perpendicular to both spline tangents. The query
returns distance minima, maxima, saddles, and zero-distance intersections
that satisfy those equations. Bounded endpoints participate when their
inward tangents satisfy the same condition. A point-sized interval uses
the source spline's tangent and includes both one-sided limits at a
positional break.

`CurvePairNormal` returns the original parameters, sides, and points.
Range endpoints bound the parameter correspondence, which may be
nonlinear. When `HasIndependentParameters` is true, both parameter
intervals can vary independently. Results are ordered by three-dimensional
distance and then by start parameters. Set `nearestOnly` to keep the first
result.

The search prunes Bézier spans by tangent and separation bounds and
refines the two stationary equations. It handles parallel and skew line
pairs, coaxial arcs, point-to-curve ranges, and shared traces. The overlap
check keeps isolated normals away from a coincident trace, including
when the traces have different degree or parameter speed. Unresolved
subdivision or arithmetic failures raise `ArithmeticException`.
