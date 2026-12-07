# Spline-surface poles

Each active side is sampled at its endpoints, midpoint, and quarter
points. The longest sampled bounding-box axis and the side's maximum
sampled tangential speed, multiplied by its parameter width, must
both fit the approximation tolerance. The default is `5e-6` model
units. The exact classification also uses a scaled extent tolerance
of `1e-12 * (1 + axisSize)` and a speed bound of `1e-5` times the
larger of one and the combined surface size. The approximate mask
includes all exact sides.

`TryEvaluateNormalAtSingularity` uses the same singular-direction and
boundary classification. Its averaged normal near a pole is a separate
quantity from the local midpoint normal returned with a pole record.
[Surface normal evaluation](surface-normals.md)

```csharp
var (exactSides, approximateSides, poles) = surface.GetSingularities(includeNormals: true);
var directions = surface.ClassifySingularity(u, v, distanceTolerance: 1e-5);
```
