# Surface curvature

```csharp
if (surface.TryEvaluateCurvature(u, v, out var curvature))
{
    var k = curvature.MaximumPrincipalCurvature;
    var tangent = curvature.MaximumPrincipalDirection;
}

if (surface.TryEvaluateNormalSection(u, v, direction, out var section))
{
    var normalCurvature = section.Curvature;
}
```

`EvaluateJet` returns the point and first and second partials in a
`SurfaceDerivatives3d` value. The same value type supports curvature and
normal sections from separately supplied derivatives. A limiting normal
can reconstruct one vanishing tangent from the remaining tangent.
The spline entry points obtain that normal through their existing
limiting-direction evaluator. The reported forms at such parameters
use the reconstructed tangent basis. When the repaired basis remains
degenerate, the operation returns `false`. A section can be returned
when its own result is finite and a full fundamental form would exceed
the double range.
