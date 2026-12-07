# Spline-surface knot continuity

To sample along U, the calculation extracts U isocurves at selected V
parameters. The other axis follows the same procedure. It keeps the
lowest continuity observed for each interior knot. A single transverse
span contributes endpoints and a midpoint. More than five distinct
transverse knots use normalized positions 0, 0.345, 0.5, 0.845, and 1.
Point-sized sections are skipped and a midpoint is retried when needed.
If all sections are point-sized, the native default G1 estimate applies.
The isocurve comparisons share the
[curve continuity classifier](curve-differential.md).
At a C0 kink, aligned surface normals can establish G1 across the knot
line, as in a herringbone parameterization of a plane. Each normal
comparison holds the transverse knot side fixed.

```csharp
var (lowestU, uKnots) = surface.GetKnotContinuities(SurfaceParameterAxis.U);
var (creasesU, creasesV) = surface.FindKnotsByMaxContinuity(SurfaceContinuityLevel.C0);
var rectangle = surface.GetDomainWithContinuity(SurfaceContinuityLevel.G1, new(u, v), new(1, -1));
```
