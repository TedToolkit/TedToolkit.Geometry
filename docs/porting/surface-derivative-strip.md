# Cross-boundary derivative strips

`BSplineSurface.CreateCrossBoundaryDerivativeStrip` places a spline
curve on one side of a degree-one transverse strip. Supply either a
constant transverse vector or a spline of displacement vectors.
The transverse domain is `[0, 1]`. The varying axis retains the
boundary curve's degree, knots, and active domain, including
unclamped knots.

```csharp
var strip = BSplineSurface.CreateCrossBoundaryDerivativeStrip(
    boundary, vectorField, SurfaceBoundarySides.MaximumV);
var (_, _, partialV) = strip.EvaluateWithDerivatives(u, 1);
```
