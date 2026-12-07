# Point-spine rounds

`ExactRoundBuilder.TryCreatePointRound` makes the part of a stationary
rolling ball between a great-circle rail and an isolated point of contact.
Moving a cylinder inward by its radius leaves its axis. Moving a ring
torus inward by its tube radius leaves its center circle. The remaining
analytic support supplies a regular plane, sphere, cylinder or cone
offset.

A crossing search starts on the collapsed curve near the center hint.
The managed Newton iteration uses signed distance and its derivative
along that curve. SolidCore uses the offset quadric's implicit equation.
The crossing must be transverse and within the given model-space
tolerance of the hint. The regular support's normal fixes the pole.
The input arc endpoints must be on the ball and in the great-circle
plane within the same tolerance. They are projected onto that plane
before constructing the patch.

`BSplineSurface.TryCreateSphericalTriangle` implements the signed
stereographic construction directly. It fits the projected far side
as a single rational quadratic arc. Inverse projection of the sector
under that arc gives a positive-weight tensor of degree (4, 2).
The complete tensor is checked against the sphere's homogeneous
identity. The pole is one control row with identical Cartesian
positions. The standalone builder puts that row at V equal to zero.
The rolling-ball builder reverses V when needed so the two bounds
follow the user-supplied support order.

`PointRoundPatch.ToBrep` gives a sheet with a ball-patch label, three
spatial edges and a singular UV trim. STEP keeps its spline chart and
pcurves. Its edge loop joins the neighboring sides through the pole
vertex, and the reader reconstructs the singular trim.

The fixed Rust probe runs both orders of the native chain-over-end-curve
regression. It extracts each resulting ball triangle and samples its
points and first derivatives. Managed tests also check perpendicular
plane, spherical and conical crossings, signed tangency, nontransverse
refusal, and the area and welded mesh of an octant. The
[spherical ball corner builder](ball-corners.md) assembles several spherical
patches once the contact directions are known. Rounds with two collapsed
offsets require further work.
