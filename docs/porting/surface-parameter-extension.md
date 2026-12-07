# Surface parameter extension

`BSplineSurface.ExtendToParameter` extends one edge of a polynomial
or rational tensor-product surface. Supply the desired U or V bound.
A parameter already in the active interval returns the original
surface. The source coordinates, parameterization, and transverse
knot vector are preserved.

```csharp
var extended = surface.ExtendToParameter(upperU, SurfaceParameterAxis.U, SurfaceExtensionMode.Reflection);
var point = surface.EvaluateExtended(u, v);
```

| Mode | Construction |
| --- | --- |
| `MaximumContinuity` | Continues the first or last active span in homogeneous coordinates. |
| `Tangent` | Reflects the interior strip across planes defined by the boundary control tangents. A common weight correction matches the seam tangent plane for rational surfaces. |
| `Ruled` | Appends a degree-elevated strip with straight generators. Varying rational weights can cause a tangent-plane jump. |
| `Reflection` | Adds the native normal-curvature correction to the reflected strip. A rational seam can retain different second partials along the tangent plane. |
