# Spline-surface normals

```csharp
if (surface.TryEvaluateNormal(u, v, out var local, sideU, sideV))
{
    // Use local as the oriented unit normal at this UV parameter.
}

if (surface.TryEvaluateNormalAtSingularity(u, v, out var average))
{
    // Use average as the representative normal near the pole.
}
```
