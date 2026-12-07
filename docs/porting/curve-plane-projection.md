# Spline projection onto a plane

`BSplineCurve.TryProjectOntoPlane` and
`HomogeneousBSplineCurve.TryProjectOntoPlane` take a `PlaneProjection3d`
and return a homogeneous spline with the original degree, expanded knots,
and active parameter interval. The source control net is immutable.

- `PlaneProjection3d.Parallel(origin, normal)` projects along the plane normal.
- `PlaneProjection3d.Parallel(origin, normal, direction)` projects along the
  given direction. For oblique projection, the magnitude of the dot product
  between the normalized direction and normal must reach `1e-9`.
- `PlaneProjection3d.Perspective(origin, normal, eye)` projects along the
  lines through the eye. The signed depth of each control changes its weight.

Both branches apply a linear map to the weighted coordinates. A parallel
projection keeps the weights at their original scale when the resulting
components fit in a double. A perspective projection divides all projected
components by the same signed eye-to-plane depth. The implementation can
rescale the whole output net by a power of two to keep its nonzero components
representable. A caller can use `TryToBSplineCurve` on a projected net of
positive degree with strictly same-sign weights and finite Cartesian controls.

The result can contain zero or signed weights. A zero output weight at a
curve parameter makes Cartesian evaluation there undefined. Projection
returns false for a degenerate configuration, an output net with all
weights zero, or a control net without a common finite scale.

## Verification

| Cases with different outcomes | Observed behavior |
| --- | --- |
| Polynomial perspective at varying depth | The native nonrational branch projects each control and uses uniform weights. Managed recomputes the weights and agrees with pointwise perspective projection. The largest sampled position gap to native is `0.902892`. |
| Parallel projection of a zero-weight control | Native reports success with nonfinite controls. Managed maps the homogeneous control directly. |
| Perspective with a zero-weight control or a control on the parallel plane through the eye | Native rejects both cases. Managed keeps the affected control at infinity and evaluates the finite parts of the image. |
| Small nonzero normal and small nonzero eye-to-plane depth | Native rejects both within its absolute thresholds. Managed normalizes the normal and retains a nonzero eye depth. |

Independent ray-plane and derivative formulas verify the successful
managed projections and 64 generated cases. The replay also checks a
common scale for extremely large and small weighted numerators.
The unit-circle projection extends the existing
[`my_test_methods` TUnit mapping](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/HomogeneousControlNetTests.cs),
which also runs the [approximation](curve-approximation.md) on the projected curve.
