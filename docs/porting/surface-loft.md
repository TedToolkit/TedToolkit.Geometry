# Interpolating lofts

`BSplineSurface.CreateLoft` builds a tensor-product spline surface that
passes through ordered section curves. It returns the surface and the
parameter of each section along the loft axis.

```csharp
var (surface, sites) = BSplineSurface.CreateLoft(sections,
    new SurfaceLoftOptions(Axis: SurfaceParameterAxis.V, Degree: 3));
var pointOnSecondSection = surface.Evaluate(sectionParameter, sites[1]);
```

The curves use the same traversal orientation. The default preparation
aligns their degrees and knots. A shared transverse domain is retained,
and differing domains are mapped to `[0, 1]`. The common spline basis
becomes the transverse basis of the loft. Set `AssumeCompatibleSections`
when the sections already share a degree and expanded knot vector.
`SectionKnotTolerance` controls optional near-knot snapping during
alignment. Its default of zero preserves distinct knots.

`SmoothClosedSeam` adds a shared end derivative when the first and last
sections coincide. A temporary interpolant through the rotated sections
estimates that derivative. This requires a loft degree of at least two.
Open lofts support degree one. As in SMLib, fitted rational weights must
fall within `[0.001, 100]`.

The managed solver uses unit weights for polynomial sections even when
the caller supplies a prepared basis with mixed rationality. The pinned
native solver discards later weights when the first section is polynomial
and compatibility preparation is bypassed. In the recorded mixed case,
the native surface misses a section by up to `0.183` model units and the
managed surface interpolates every section within `1.08e-15`.
