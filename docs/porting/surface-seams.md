# Spline-surface closure and seams

```csharp
var (isClosed, continuity) = surface.EvaluateClosure(SurfaceParameterAxis.U);
var isPeriodic = surface.IsPeriodic(SurfaceParameterAxis.U);
var (directions, oppositePoints) = surface.FindSeam(new(u, v));
```
