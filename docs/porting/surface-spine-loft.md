# Spine lofts

`BSplineSurface.CreateSpineLoft` interpolates ordered B-spline or NURBS
sections guided by a spline spine. Supply one increasing spine parameter
per section. The result includes the surface's own chord-length section
parameters, which are computed after placement and can differ from the
spine sites.

```csharp
var (surface, sites) = BSplineSurface.CreateSpineLoft(sections, spine, spineSites,
    new(Derivatives: SpineLoftDerivatives.AllSections, InitialNormal: new Vector3d(0, 0, 1)));
var section = surface.CreateIsoCurveAtU(sites[1]);
```
