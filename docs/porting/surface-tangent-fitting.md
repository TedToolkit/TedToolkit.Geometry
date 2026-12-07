# Grid interpolation with boundary tangents

`BSplineSurface.InterpolateGridWithTangents` fits a polynomial surface to a
rectangular point grid with V varying fastest. Supply one
`SurfaceInterpolationAxis` per direction with the sample count, degree,
and optional parameter array. An empty parameter array uses chord-length
spacing. With explicit sites, the fit stays on the supplied U and V domains.

```csharp
var surface = BSplineSurface.InterpolateGridWithTangents(points,
    new(uSites.Length, 3, uSites, startConstraints: uStartTangents),
    new(vSites.Length, 3, vSites));
```

Each start or end constraint list has one entry per transverse sample.
For example, the minimum U list supplies `dS/du` at the first U site for
each V site. A null entry leaves that sample unconstrained. Without
either list, the fit checks whether the two boundary sample lines coincide
within `1e-7`. For a closed direction it uses the chord across the seam's
two adjacent rows to give the opposing samples matching endpoint partials.
An explicit list of all nulls suppresses automatic closure for that axis.

The default uses tangent directions. Each vector is normalized and scaled
by the length of the sample polyline along its axis divided by the width
of the parameter interval. Select `SplineEndpointConstraintKind.Derivative`
to preserve the vector's magnitude and supply explicit sites in both axes.
An axis may also take a clamped expanded knot vector on its site domain.
Each constrained side adds one knot and one control position to that axis.
A constrained axis requires degree two or higher. The native endpoint
difference rows use both diagonal and off-diagonal coefficients, and the
degree-one band has space for only the diagonal.

## Verification

The original `my_test_bsplinesurface_nlib` interpolation block uses
automatic bicubic spacing. That block remains in the existing TUnit test,
and the supplied-parameter cases are checked by the standalone replay.
