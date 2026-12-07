# Spline isocurves

```csharp
BSplineCurve full = surface.CreateIsoCurveAtU(u);
BSplineCurve clipped = surface.CreateIsoCurveAtU(u, new ParameterInterval(v0, v1));
var (point, tangent) = clipped.EvaluateWithDerivative(v);
```

Supply a fixed parameter in the closed domain of its axis. The
optional clip must have positive width and lie within the varying
domain. Points and first derivatives follow the original surface
parameterization. At a clipped endpoint the derivative comes from
inside the retained interval. Within an untrimmed section, choose
`SplineKnotSide.Left` or `Right` to evaluate either side of a crease.
