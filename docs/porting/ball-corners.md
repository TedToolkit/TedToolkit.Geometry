# Spherical ball corners

`BrepPrimitives.TryCreateBallCorner` constructs an open shell on a given sphere.
Supply at least three contact directions in cyclic order. Either winding is
accepted. The shell's natural face normals point outward by default and can be
turned inward. The contacts must form a strictly convex loop of minor
great-circle arcs.

`ExactRoundBuilder.TryCreatePlanarBallCorner` accepts planar supports in the
same cyclic order. Each support's signed offset places the center on the
chosen side of its plane. The solver intersects the first three offset planes
in coordinates relative to the first plane and checks the distance to every
support. The perpendicular feet supply the contact directions. Every offset
must have the same magnitude, and the first three planes must determine a
unique center.

`ExactRoundBuilder.TryCreateBallCorner` also solves a ring of two planes and
one sphere, cylinder, or cone. The offset planes define a line. Restricting
the curved offset's implicit equation to that line gives a quadratic, or a
linear equation when the direction is parallel to a cone generator. The
solver scales the length variable and evaluates the two roots without
subtractive cancellation. The center hint ranks candidate centers by distance.
The signed distances to the original supports determine the contacts and
validate the chosen sheet of the cone.

With one or zero planes, `TryCreateBallCorner` starts Newton iteration at the
supplied center hint. It expresses the three offset equations in local scaled
coordinates and uses a Krawczyk enclosure with outward interval rounding to
prove a unique root in a small box around the iterate. A singular Jacobian or
failed enclosure causes the solve to fail. The signed-distance checks then
verify the ball against the original model-space supports.

The construction follows `ball_corner_edge_geom` in SolidCore's
`blend/blend_corner/ball.rs`. A polygon uses triangles with the first contact as
the common pole. When a single wide triangle cannot represent its opposite side
as one projected arc, the builder tries the point on the sphere equally far
from the three contacts. The point must lie inside the triangle. A successful
split uses three patches sharing that point as their pole.

Each face is an exact rational spline of degree (4, 2), with a singular trim
along the collapsed row. Adjacent faces reuse one spatial edge and agree on the
edge's parameterization. Record exchange preserves the ball labels and shared
topology. STEP exchange preserves the rational charts and edge pcurves and
recovers the collapsed trims from the pole vertices.

The pinned Rust probe rounds the square pyramid from `pyramid_apex_is_the_ball`
and a sharper three-face apex whose side normals are 116 degrees apart. It
validates both solid bodies and samples points and first derivatives on the two
square-pyramid patches and the three sharp-apex patches. TUnit compares the same
charts after solving from the side planes. It also compares the square pyramid
when the center and directions are supplied directly.

The same probe rounds quarter-sphere, quarter-cylinder, and quarter-frustum
solids. Each yields one ball patch touching two planes and a curved support.
TUnit compares the native center, contacts, points, and first partials, then
projects the vertices independently onto their supports to check signed
tangency. Other tests choose between two sphere roots using distant hints,
reject a cone's other nappe, and exercise missed, tangent, coincident, and
collapsed offsets.

The native probe also rounds the intersection of three spheres and a two-sphere
lens clipped by a plane. TUnit compares the certified centers, contacts,
points, and first derivatives for both. The native isolated and tangent
three-sphere regressions are also covered in TUnit, along with coincident
offsets and a translated sphere–cylinder–cone system at two scales.

The wide triangle from `a_large_triangle_fans_into_three_patches_on_the_sphere`
also checks the common pole, both normal orientations, STEP exchange and a
welded disk mesh. Independent tests check area from the solid angle, both lifts
of shared edges, opposite trim traversal, an octant, and invalid contact loops.
Planar contact tests translate and skew the supports, reverse one chart, and
check refusal when the offset planes disagree or meet along a line.

[Uniform rounded boxes](rounded-boxes.md) join the ball patches to cylindrical
rounds with shared edges in a closed solid. For general supports, clipping
against adjoining rounds and inserting the joined faces remain open.

## Spherical patch queries and offsets

`BrepFace.TryGetBallPatch` verifies that a face's rational support lies on the
sphere identified by its ball label. For a Record pair,
`SurfaceConverter.ToBallPatch` accepts the ball definition and the spline form
and performs the same certification. The certificate checks the Bernstein
coefficients of the sphere equation after clearing the denominator. Its
geometric tolerance is relative to the sphere, with an allowance for rounding
in the coefficient calculation.

`BallPatchSurface3d.IsCurveOnSphere` applies that equation to each Bézier
span of a spatial spline boundary. `BrepConverter.ToKernel` keeps an imported
ball label only when its surface form and every complete spline edge form in
its loops certify. This includes the parts of a spline beyond the edge's
modeled interval. If a certificate fails, import retains the authored spline,
modeled UV rectangle, edges, and trims as an ordinary spline face. Singular
trims use their existing vertices.

`BallPatchSurface3d` evaluates points, first partials, and distance bounds on
the original spline chart. Its signed offset scales the spline about the
sphere center, keeping the weights and knots. The midpoint's natural normal
selects whether a positive offset grows or shrinks the radius.
`WouldOffsetCollapse` tests the remaining radius against the supplied
tolerance. A spatial similarity moves the center and scales the radius with
the spline.

The WR-697 comparisons exercise inward and outward normals, knot insertion,
a radius close to collapse, uniform scale and rotation, and refusal of
incorrect sphere definitions. TUnit also checks a clipped distance against its
closed-form value and rejects a radius perturbation at a distant center. The
boundary tests compare the native decisions for a chord with on-sphere
endpoints, a displaced interior control, and an off-sphere extension of an
otherwise valid trim.
[SolidCore observations](../../tests/Reference/surface_distance_bounds.solidcore.json)
