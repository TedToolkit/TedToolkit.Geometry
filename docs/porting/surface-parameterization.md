# Surface parameterization

```csharp
BSplineSurface mapped = surface.Reparameterize(new Bounds2d(1, 2, 3, 4));
BSplineSurface oriented = mapped.SwapUV().ReverseU();
var (point, du, dv) = oriented.EvaluateWithDerivatives(u, v,
    SplineKnotSide.Left, SplineKnotSide.Right);
```
