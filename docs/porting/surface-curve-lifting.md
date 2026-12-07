# Lift a UV curve to model space

`BSplineSurface.LiftCurve` takes a spline whose X and Y coordinates
represent U and V. It returns a spatial B-spline and a maximum sampled
deviation in model units. An optional curve interval selects the segment
to trace. An optional UV rectangle supplies the bounds for evaluation.

```csharp
var (edge, maximumSampledDeviation) = surface.LiftCurve(uvCurve, 0.001);
```

For a degree-one, two-control UV curve along an isoparametric direction,
the routine extracts the exact surface section, clips it to the requested
UV rectangle and curve interval, and sets its orientation and parameter
interval. The reported geometric fitting deviation for an exact section
is zero. The original rational UV speed can differ from the affine
parameterization of that section.

## STEP parameter curves

`SurfaceOfRevolution3d.LiftStepCurve` takes U in degrees and V in the
surface's STEP units. It evaluates the surface at the source UV coordinates
and applies the chain rule before fitting in model space. A linear UV spline
with a constant coordinate yields an exact meridian or parallel over the
requested interval. A general UV spline is split where it meets the edges
of the clipping rectangle or crosses a generator knot below C1. The tangent
on each side uses the approached generator span. At a clamp, the clamped
coordinate contributes zero to the tangent along the outside segment.

```csharp
var cylinder = SurfaceOfRevolution3d.CreateCylinder(Frame3d.Identity, 10, new ParameterInterval(-2, 4));
var stepUv = new BSplineCurve(1, [new Point3d(30, 0, 0), new Point3d(120, 2, 0)], [0, 0, 1, 1]);
var (trace, deviation) = cylinder.LiftStepCurve(stepUv, 1e-5);
```

`BSplineSurface.CreatePlanePatch` and `CreateParameterizedExtrusion` return
exact splines in physical UV coordinates. Use `BSplineSurface.LiftCurve`
directly on either representation.

The reversed cylinder parallel is trimmed to the requested source subinterval.
The native shortcut keeps the full source arc and assigns it the subinterval's
parameter range. On the clamped diagonal the pinned native implementation
reports approximately `5.55e-4` with a requested `1e-5`. The managed lift
splits at the two clamp crossings and stays within `1e-5` at the replay
samples.
