# Full spline-surface control-net variation

Turning sums the angles between successive retained directions in each
polygon and takes the largest sum for each axis. It skips points closer
than `distanceTolerance` to the last retained point. The default is `1e-5`
model units, and zero retains every distinct point. Chord height always
considers the full polygon. Turning angles are returned in radians.

```csharp
SurfaceVariationEstimate variation = surface.EstimateControlNetVariation(distanceTolerance: 1e-5);
double twistEstimate = variation.DiagonalChordHeight;
```
