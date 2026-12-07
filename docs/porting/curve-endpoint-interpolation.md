# Endpoint-constrained B-spline interpolation

`BSplineCurve.InterpolateWithEndpointConstraints` fits an open
clamped polynomial spline of degree two or higher. Each end can
accept a derivative in parameter units, a nonzero tangent
direction, or no constraint. Direction inputs are normalized and
given a derivative magnitude equal to the sample polygon length
multiplied by the domain width, following the pinned routine.
The C# API allows the two ends to use different constraint kinds.

Supply strictly increasing sample parameters to fix the domain.
Omit them to compute chord-length parameters on the suggested
knot vector's domain, or on `[0, 1]` for an empty suggestion.
The low-level chord path requires positive distances between
successive points and supports chords shorter than the SM_API
point-interpolation cutoff when their parameters remain distinct.

The result exposes both `Curve`, on the selected basis, and
`UpdatedKnots`, the original suggestion merged with the fallback
knots. The input suggestion is read-only. When its degree matches
the curve's and its multiplicities are compatible, the multiset
difference between `UpdatedKnots` and `Curve.Knots` can be inserted
with `BSplineCurve.InsertKnots` to refine the curve onto the
augmented basis. With an empty suggestion, `UpdatedKnots` is the
curve's own knot vector.

## Verification

The replay compares parameters to `2e-14`, derivative inputs to
`4e-13`, augmented knots to `3e-13`, control nets to `2e-12`, and
position and derivative evaluations to `5e-11`. Each comparison is
scaled by `max(1, abs(native), abs(managed))`. The largest observed
scaled difference was `1.421e-14`. The replay also checks the
interpolation equations for 144 generated fits and verifies that
the six refinements preserve points and derivatives at the samples
and augmented knots.
