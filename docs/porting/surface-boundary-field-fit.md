# Fitted cross-boundary derivative fields

`BSplineSurface.CreateFittedCrossBoundaryDerivativeCurve` takes a
surface side and optional data at both ends of that side. The returned
spline's XYZ coordinates are a transverse first partial in the
increasing fixed-axis direction. Its parameter follows the side's
varying axis on the original active surface domain.

```csharp
var field = surface.CreateFittedCrossBoundaryDerivativeCurve(
    SurfaceBoundarySides.MinimumV,
    start: new(TransverseDerivative: startPartialV),
    end: new(Twist: endPartialUV));
```

The cubic shortcut in SMLib puts its result on the unit interval.
The managed fit keeps the original parameter units. For a quadratic
basis with an off-center knot, it scales each endpoint control by
that endpoint's own span width. The constrained native linear
shortcut returns success without a curve. The managed cubic fit
interpolates both endpoint rates on that input. Rational surfaces
use evaluated Cartesian partials, including for the interior
samples. The native routine uses a homogeneous control-row
difference as its intermediate field.

## Verification

The replay also covers eight constrained linear fits, eight exact
rational fields, and eight constrained rational fits with multiple
spans. It checks all endpoints and 480 independent source evaluations
or collocation samples. The largest endpoint or source-sample gap is
`3.15e-14`. The upstream executable tests have no direct field-fit
case.
