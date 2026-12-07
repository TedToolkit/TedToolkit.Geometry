# Sample-based surface knot removal

`BSplineSurface.RemoveKnotsAtSamples` simplifies an existing tensor-product
spline using user-supplied U and V sites. Each sequence contains at least
two finite nondecreasing parameters in the corresponding active domain.
The method returns the surface and the number of copies removed from
each axis. Use `removeU` and `removeV` to select the removal directions.

```csharp
var (simplified, removedU, removedV) =
    surface.RemoveKnotsAtSamples(uSites, vSites, tolerance: 0.01, removeV: false);
```

For polynomial surfaces, the residual uses Cartesian controls. For rational
surfaces, it uses the four homogeneous coordinates `(wx, wy, wz, w)`.
The stored weight scale therefore affects the tolerance. Multiply the
tolerance by the same factor when comparing uniformly scaled rational
weights. The result requires finite positive weights. This operation
differs in its acceptance criterion from the
[surface-wide deviation bound used by `RemoveKnots`](surface-knot-removal.md).
