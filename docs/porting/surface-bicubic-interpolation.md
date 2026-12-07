# Bicubic grid interpolation

`BSplineSurface.InterpolateBicubicGrid` fits a bicubic polynomial spline
through a rectangular grid with V varying fastest. Each parameter interval
on the unit square is proportional to the sum of its chords across the
grid. Endpoints are clamped. Every interior sample site is a double knot,
giving a spline with continuous first partials across the patch joins.

```csharp
var surface = BSplineSurface.InterpolateBicubicGrid(points, countU, countV);
var constrained = BSplineSurface.InterpolateBicubicGrid(
    points, countU, countV, SurfaceBicubicTangentEstimation.Bessel, normals);
```

Akima estimates the tangent direction by weighting adjacent chords with
the magnitudes of the neighboring chord cross products. Bessel uses a
local quadratic through the sample sites. The algorithm scales each unit
tangent by the length of its sample line and estimates the mixed partial
from changes in the two tangents. These derivatives determine the Bézier
controls. If the first and last sample lines along a direction coincide
within the SMLib model tolerance, chord estimation wraps at the seam.
Optional nonzero normals constrain the nearby controls to the associated
tangent plane.

Use a grid with at least three sites along each axis. The native chord
extrapolation reads a second chord at both ends. With two sites that chord
has no defined value. The C# API rejects these grids and reports arithmetic
failure for grids with collapsed parameter intervals or undefined tangents.
