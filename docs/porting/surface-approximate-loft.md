# Approximate lofts

`BSplineSurface.ApproximateLoft` fits a compact spline surface through
the end sections and within a model-space tolerance of the other
sections. It returns the site of each fitted section. Provide explicit
sites to fix the parameterization, or omit them to start with averaged
chord-length sites. The fit can adjust automatic interior sites by
projecting across Greville samples on each section.

```csharp
var (surface, sites) = BSplineSurface.ApproximateLoft(sections, tolerance: 0.05,
    options: new(Degree: 3, InitialDegree: 2, SectionTolerance: 0.001));
var fittedSection = surface.CreateIsoCurveAtU(sites[1]);
```

Preparation aligns the transverse spline bases. `SectionTolerance`
permits common transverse knot removal, separately from the
longitudinal fitting tolerance. The final deviation from a corresponding
point on a prepared section is bounded by the longitudinal tolerance.
When both budgets are active, their sum bounds the deviation from the
original section under the prepared parameterization.
