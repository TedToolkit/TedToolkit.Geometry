# Local surface shape

```csharp
var first = surface.EvaluateJet(u, v);
var second = other.EvaluateJet(otherU, otherV);
var compared = first.TryMatchLocalShape(second,
    distanceTolerance: 1e-5, angleTolerance: 1e-4, curvatureTolerance: 1e-3,
    out var matches);

var basis = new SurfaceTangentBasis3d(first.DerivativeU, first.DerivativeV);
var projected = basis.TryProject(direction, out var uvDirection);
```
