# Signed pivot minima

```csharp
var projection = PlaneProjection3d.Parallel(pivot, new Vector3d(0, 0, 1));
var minima = first.FindSignedPivotMinima(second, projection, new Vector3d(1, 0, 0),
    interval: new ParameterInterval(0.2, 0.8));
```

`CurvePairPivotMinimum` keeps both original spatial points, parameters,
and knot sides. The angle is in radians in `[-π, π)`, with antipodes
represented by `-π`. Projected radii at the pivot or within its normalized
roundoff floor are excluded. Range endpoints describe the extent of
the correspondence, which may be nonlinear. When the parameters can
vary independently, the result describes the product of their intervals.
`angleTolerance` retains angular candidates within the given band, in
radians, above the lowest angle. `singleResult` keeps the first result
in ascending angle and parameter order.

The solver clips the second curve to the selected side, splits both
curves at radial stationary points, and searches each shared interval
of radii. Bernstein enclosures bound the difference of angular slopes
before root refinement. The search also handles constant radii,
continuous rotated correspondences, and antipodal contacts. Arithmetic
failures and unresolved subdivisions raise `ArithmeticException`.
