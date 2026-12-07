# Surface-normal curve crossings

```csharp
var hits = trace.IntersectAlongSurfaceNormals(spatialCurve,
    traceInterval: new ParameterInterval(0, 1), tolerance: 1e-7);
if (trace.TryIntersectAlongSurfaceNormal(spatialCurve, 0.4, 0.6, out var hit))
{
    double signedOffset = hit.SignedNormalDistance;
}
```

The solver zeros the dot products of the surface-to-spatial gap with
the two unit surface tangents. Its Jacobian uses the spatial derivative,
the trace derivative, and the rates of the two surface tangents along
the trace. Both signs of the normal distance are valid. The tolerance
validates the tangential residual in model units, with a floating-point
roundoff allowance. A crossing needs two independent surface tangents.
