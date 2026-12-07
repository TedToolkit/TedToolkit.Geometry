# Surface distance extension

`BSplineSurface.ExtendBoundaryByDistance` extends one specified edge of a
polynomial or rational tensor-product surface. `ExtendByDistance` applies the
same construction to a selection of open sides. Both operations preserve the
source geometry and its parameterization on the original domain.

```csharp
var extended = surface.ExtendBoundaryByDistance(0.5, SurfaceBoundarySides.MaximumU);
var widened = surface.ExtendByDistance(0.5,
    SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU,
    SurfaceExtensionMode.Reflection);
```

The relative tolerance controls the arc-length solve of each sampled curve.
Averaging the resulting parameters and building a surface strip can yield a
different length along each isocurve. The difference can be substantial with
varying rational weights. Use `ExtendToParameter` when the exterior parameter
itself is prescribed.
