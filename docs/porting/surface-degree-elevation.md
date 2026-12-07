# Surface degree elevation

```csharp
BSplineSurface elevated = surface.ElevateDegreeU(4).ElevateDegreeV(3);
var (point, du, dv) = elevated.EvaluateWithDerivatives(u, v);
```
