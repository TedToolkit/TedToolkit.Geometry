# Derivative-constrained surface shaping

```csharp
var shaping = surface.PrepareDerivativeShaping(
    [new(uv), new(uv, OrderU: 1, OrderV: 1)], movableU, movableV);
var edited = shaping.Apply(surface, [positionChange, mixedPartialChange]);
var updated = shaping.Apply(edited, [furtherPositionChange, furtherPartialChange]);
```

The optional masks select movable control rows and columns. A control
is eligible only when both flags are true and a constraint's span
supports it. Empty masks enable the whole axis. The plan is reusable
with any surface on the same degree, knot, and weight lattice.
Applying it changes the selected Cartesian controls and leaves the
input surface, knots, and weights intact. A plan with no movable
controls returns the input surface.

## Verification

Independent checks measure the attained displacements, minimum
motion, and orthogonality of the least-squares residual to the
movable basis columns. They also cover masks, both sides of a
repeated knot, weighted endpoints, rational orders above the
degree, and unclamped knots. The upstream executable tests have
no direct derivative-shaping case.
