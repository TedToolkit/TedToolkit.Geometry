# Bilinear Coons patches

`BSplineSurface.CreateCoonsPatch` fills a four-sided boundary with a
tensor-product B-spline surface. Pass the two curves that run in increasing
U at minimum and maximum V, then the two that run in increasing V at
minimum and maximum U.

```csharp
var patch = BSplineSurface.CreateCoonsPatch(bottom, top, left, right);
var (point, du, dv) = patch.EvaluateWithDerivatives(u, v);
```

## Verification

The replay also checks 1,452 boundary points and tangents against the
original input curves, applying the chain rule for rational edges.
Cases include a bilinear quadrilateral, mixed degrees and knots,
nonunit and mismatched domains, mixed polynomial and rational edges,
near-knot policies, and near and far corner gaps. A separate 33-by-33
grid checks exact refinement of a signed native net whose denominator
stays positive. The replay confirms that the managed constructor
rejects a gap beyond tolerance and a denominator that changes sign.
An additional managed check verifies preservation of a boundary
coefficient when the incident corners have much larger coordinates.
The upstream executable regression suite has no direct bilinear Coons
case. These checks run as a dedicated differential probe.
