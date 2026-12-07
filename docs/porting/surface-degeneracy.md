# Spline-surface degeneracy and flat corners

`BSplineSurface.ClassifyDegeneracy` reports `Point`, `Curve`, or `None`
over the active UV rectangle or a supplied subrectangle. `IsDegeneratePoint`
and `IsDegenerateCurve` expose the same classification as predicates.
The tests use fixed samples, including the corners and center, and
derivatives from inside the rectangle at its maximum U and V edges.

```csharp
var degeneracy = surface.ClassifyDegeneracy(rectangle, distanceTolerance: 1e-6);
var (corners, locations) = surface.GetFlatCorners();
```
