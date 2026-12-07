# Fit a four-sided subsurface

`BSplineSurface.ApproximateSubsurface` fits a polynomial patch inside
four spatial boundary splines paired with their traces in the source UV
domain. A `SurfaceBoundaryCurves` value identifies each side by name.
Orient the two U-constant sides toward increasing V and the two V-constant
sides toward increasing U. Adjacent edges should meet at their corners.
Each curve can have its own parameter interval before the fit normalizes
it to `[0, 1]`. The source can be rational, and both sets of boundary
curves must be polynomial.

```csharp
var (patch, parameterMap) =
    surface.ApproximateSubsurfaceWithParameterMap(uvEdges, spatialEdges);
var sourceUv = parameterMap.Evaluate(0.5, 0.5);
var sourcePoint = surface.Evaluate(sourceUv.X, sourceUv.Y);
```

The optional map interpolates the projected source UV coordinates with
a biquadratic spline. On the edges it projects the UV samples onto the
respective parameter boundary. Both outputs use `[0, 1] × [0, 1]`.
When an axis has more than 70 sample intervals, the map uses every other
site along that axis. The managed version keeps the paired coordinates
from the same site. The native dense-U and dense-V cases each show a
coordinate sampled at a stale index.
