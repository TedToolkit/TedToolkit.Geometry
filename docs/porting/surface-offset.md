# Spline-surface offsets

```csharp
var outward = surface.ApproximateOffset(0.2, 0.001);
var inward = surface.ApproximateOffset(-0.2, 0.001, SurfaceOffsetParameterization.ChordLength);
```
