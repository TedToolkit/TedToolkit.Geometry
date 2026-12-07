# Grid interpolation with prescribed edges

`BSplineSurface.InterpolateGridWithBoundaries` fits a surface to a
rectangular sample grid with V varying fastest. Name the four polynomial
curves by the parameter held fixed on each edge. The curves run toward
increasing parameter and should agree at their shared corners. The
surface inherits its degrees and domains from the compatible edge pairs.

```csharp
var edges = new SurfaceBoundaryCurves(
    MinimumU: left, MaximumU: right, MinimumV: bottom, MaximumV: top);
var surface = BSplineSurface.InterpolateGridWithBoundaries(points, countU, countV, edges, uSites, vSites);
```

The default computes chord-length sites from the sample grid. Uniform
and centripetal spacing are also available. Supply both site arrays to
choose their placement, with any needed affine mapping to the edge domains.
With `parameterization: null`, each axis without an explicit site array
uses the ordered projection of the two boundary sample lines and blends the resulting
parameters for each interior fit. The fit uses the first forward polyline
leg containing each orthogonal projection. Its chord-height tolerance
is `0.001` times the estimated curve length.

## Verification

The pinned native projection rejects one translated-domain fit because
blending two equal endpoint parameters can shift the endpoint by one ulp.
The C# blend preserves equal parameters exactly. The translated result
matches the native unit-domain fit after reparameterization, including its
full control net and 180 one-sided jets.

The original `my_test_bsplinesurface_nlib` call provides no boundary
curves. The prescribed-edge cases use the standalone replay.
