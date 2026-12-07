# Point-cloud surface shaping

`BSplineSurface.ShapeToPointCloud` deforms a polynomial or rational
B-spline surface toward finite spatial samples. The original surface is
immutable. Each edge preserves position by default. Specify a positive
order to preserve transverse derivatives up to that order on the edge.
The orders are bounded by the degree of the fixed parameter axis.

```csharp
var fit = surface.ShapeToPointCloud(points, tolerance,
    new SurfaceShapingBoundaryOrders(MinimumU: 1, MaximumU: 0, MinimumV: 0, MaximumV: 1));
```

`MaximumFilteredError` is the largest mean of the spatial residuals
in the consecutive windows centered on each retained site. Each window
extends up to `max(1, (retainedCount - 1) / 20)` entries in both directions,
using integer division. `WithinTolerance` reports whether this maximum
is strictly below the requested model-space tolerance. If an iteration
increases the error or improves it by less than one percent of the
current mean filtered error, the method returns the stopping candidate.
It also returns the current result if it runs out of refinement.
With no retained sites, it returns the original surface, zero solves,
and positive infinite error.

The managed method uses closest points on the spline for projection.
SMLib projects to an approximate quadrilateral surface, so projected
sites can differ on curved bases. The managed residual windows use the
retained count at both ends to handle filtered samples.

## Verification

Independent managed checks cover rational underdetermined, square,
and overdetermined solves, unclamped and curved bases, discarded edge
samples, and exhausted refinement. The upstream executable tests
have no direct cloud-shaping case.
