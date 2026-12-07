# Partial spline-surface control-net statistics

The result contains the four Cartesian control points at the corners of the
selected grid, an unpadded world-axis box, and an unpadded oriented box.
The oriented basis follows the [full control-net enclosure](surface-control-net-bounds.md),
using the selected grid's corner chords. Both boxes include every control in
the selection. Positive rational weights preserve the control hull over
the returned spans.

```csharp
SurfaceControlNetStatistics stats = surface.GetControlNetStatistics(uvBounds);
double uHeight = stats.ChordHeights.U;
double vTurn = stats.TurningAnglesRadians.V;
```
