# Surface extraction and splitting

```csharp
BSplineSurface patch = surface.Extract(new Bounds2d(u0, v0, u1, v1));
var (lower, upper) = patch.SplitU(uCut);
var lowerJet = lower.EvaluateWithDerivatives(uCut, v);
var upperJet = upper.EvaluateWithDerivatives(uCut, v);
```

The tensor-product edit applies the curve extraction or split to
each control line along the chosen axis. The spline curve routines
refine the knots and blend weighted controls. Editing one axis
leaves the other knot vector intact.
