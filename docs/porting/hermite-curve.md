# Cubic Hermite curves

`HermiteCurve3d` is an `ICurve3d` defined by a position and first derivative
at each end of `[0, 1]`. `EvaluateWithDerivative` returns the position and
first derivative. `EvaluateJet` includes the second and third derivatives,
and `EvaluateDerivatives` writes zero at orders above three. The default
value represents a constant curve at the origin.

At a stationary point the evaluated first derivative is zero.
`TryGetTangentDirection` can compute the tangent limit from the first
nonzero higher derivative. At an interior cusp the requested side selects
the direction. Domain endpoints use the side inside the interval.

`CopyBezierControlPoints` provides the two endpoints and two inner controls.
`ToBSplineCurve` uses those points and four copies of each endpoint knot
to represent the same cubic. The [approximation fitter](curve-approximation.md)
uses the same Bézier construction for its spans.

- `GetBounds(interval)` evaluates the interval endpoints and the roots of
  the three coordinate derivatives.
- `GetControlBounds()` encloses the four Bézier controls in world coordinates.
- `GetOrientedControlBounds()` encloses the same controls in the chord and
  start-tangent basis. A short or closed chord uses the world axes.
- `GetDerivativeDirectionBounds()` encloses the nonzero derivative control
  directions.
- `GetChordHeight()` measures the distance of the two inner controls to the
  endpoint segment. For a chord shorter than `1e-12`, it returns the control
  polygon length.
- `GetControlPolygonTurn()` sums the angles between successive nonzero control
  edges in radians.

`TryOffset(normal, distance, out curve)` constructs a cubic approximation to
a planar offset, using the sign of `tangent × normal` at the endpoints.
It covers the straight, parallel-end, and general Hermite offset branches.
In the planar general case it also interpolates the theoretical offset at
the midpoint. Degenerate endpoint directions and nonfinite results return
false. A zero distance reuses the source value.
