# Bounded spline-surface point drops

```csharp
var domain = new Bounds2d(0.1, 0.15, 0.9, 0.85);
if (surface.TryDropPoint(target, out var drop, domain))
{
    Point2d uv = drop.Parameters;
    Point3d witness = drop.Point;
}
```

- `Closest` accepts constrained minima at a UV edge, a corner, or a knot line.
- `Normal` requires the connector to be perpendicular to the available surface tangents.
  It can select a farther normal point when the closest boundary point fails that condition.
- `OnSurface` accepts a closest drop within the supplied model-space distance tolerance,
  with a roundoff allowance proportional to the control net.

The search extracts clipped rational Bézier patches using the
original knots. It solves the patch boundaries as bounded spline
curve queries. Interior subdivision uses the control hull and
distance-gradient bounds. A two-variable Newton solve uses the
first and second partial derivatives of the rational patch to
refine stationary candidates. Squared-distance Bernstein coefficients
identify distances independent of either parameter, including the
angular parameter of a rational cylinder for a point on its axis.

A preferred UV selects among equivalent best distances.
[Global surface-point queries](surface-point-queries.md) expose
isolated and rectangular solution components. Curve-on-surface endpoint
deformation uses a seeded local closest drop. A standalone seeded API,
target seam direction, and general nonrectangular components remain open.
[Endpoint projection](curve-on-surface.md#endpoint-deformation)
The bounded solver raises
`ArithmeticException` if the geometry or subdivision cannot be
resolved within the available floating-point precision.
