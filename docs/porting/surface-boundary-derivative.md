# Cross-boundary derivative curves

```csharp
var field = surface.CreateCrossBoundaryDerivativeCurve(SurfaceBoundarySides.MaximumU);
var value = field.Evaluate(v);
var partialU = new Vector3d(value.X, value.Y, value.Z);
```
