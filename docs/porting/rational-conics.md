# Rational planar conics

`RationalConic2d` represents the original planar parameter chart of
SolidCore's `curve/conic.rs` as an immutable C# curve. The curve can also
be read as an `ICurve3d` in XY with zero Z. Its placement is a
counterclockwise angle in radians followed by a translation.

| Kind | Natural parameter interval |
| --- | --- |
| Ellipse | `[-1, 3]`, with one rational half-turn on each side of `1` |
| Hyperbola | `[-1 + 1e-6, 1 - 1e-6]` |
| Parabola or line | `[-999, 999]` |

The curve provides the point and first two derivatives. The second
derivative at the ellipse join uses the lower half-turn. Stationary
tangent repair is opt-in and uses the next derivative as in the pinned
WR-27 fix. A finite parameter outside the natural interval can be
evaluated where the rational formula is finite.

`GetImplicitEquation` returns the six coefficients in placed
coordinates. `IntersectLocalEquation` takes coefficients in the
conic's natural frame. `Intersect` accepts another placed curve and
returns both original parameters and the evaluated gap. For a
parabola the C# substitution sends the polynomial coefficients to the
solver in ascending power order. The pinned parabola-first route
reverses these coefficients. A horizontal line at `y = 4` and a
unit parabola give `t = 2` in the pinned line-first route and both
managed operand orders.

`LegacyCurveReader.Read` reads archived type `14020` in text and both
binary byte orders. It preserves the stored parameter chart and
converts the archive's clockwise angle to the C# placement convention.

[Pinned Rust observations](../../tests/Reference/rational_conic.solidcore.json)
cover positions, derivatives, tangent repair, knot filtering, implicit
coefficients, parameter inversion, isolated intersections, and archived
record boundaries.
