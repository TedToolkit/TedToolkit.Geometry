# Line and plane intersections with spheres and conics

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_LineIntersectSphere` | `Sphere3d.TryIntersectLine` |
| `smgu_LineCoPlanarCircleIntersect` | `Circle3d.TryIntersectProjectedLine` |
| `smgu_LineCoPlanarEllipseIntersect` | `Ellipse3d.TryIntersectProjectedLine` |
| `smgu_CirclePlaneIntersect` | `Circle3d.TryIntersectPlane` |

## Line queries

Each parameter uses the original line parameterization, so the same parameter
evaluates a point with `Line3d.Evaluate`. A successful query can return zero
results. A failure leaves the caller's destination untouched.

The sphere query distinguishes a miss, touching, crossing, and grazing.
Touching uses the perpendicular projection, including a near miss inside the
caller tolerance and a hit inside the native numeric touching band
`1e-12 * (1 + radius)`. A grazing result carries the two ordered crossings
with the perpendicular projection between them.

The managed sphere measures line distance with a cross product. The pinned code
subtracts two squares, which can erase the perpendicular offset for a line
defined far away. The `remote-miss` and `remote-secant` fixtures record that
effect. The managed half-chord expression uses the factored difference of
squares without squaring the radius. It accepts the `tiny-secant` case that the
pinned sphere routine rejects because of its fixed discriminant threshold.

For circles and ellipses, the input line is projected to the shape's plane.
The circle solver uses a closest projection outside the radius within tolerance
and merges close grazing crossings. In the uncertain grazing range it compares
the projected radial error with the worse error of the two calculated endpoints.
The pinned code checks one endpoint. The `different-endpoint-errors` fixture
shows the consequence when the second endpoint rounds farther from the circle.
Projected direction validity uses the angle to the plane. This preserves line
parameters after a uniform change in the direction's magnitude, as shown by
`slow-line`.

`Ellipse3d` stores a right-handed frame and two positive radii. Its solver
rescales the X coordinate and direction by the ratio of Y radius to X radius,
leaving the original line parameter unchanged. As in SMLib, the tolerance
applies in the resulting circular coordinates. Direct multiplication preserves
a small radius ratio that is rounded away when the native scale is computed
as a correction to one. The `extreme-aspect` fixture exercises that case.

## Circle-plane query

The solver restricts the plane equation to the XY coordinates of the circle's
frame and finds the crossings on the resulting line. It returns points in the
direction of the ordered cross product of the circle and plane normals.
Parallel planes report coincidence separately and write no points. The
distance comparison uses the inclusive caller tolerance, so identical planes
coincide at zero tolerance. The angular cutoff is `1e-12` on the in-plane
normal length, matching the plane intersection scale. The pinned circle-plane
routine uses a squared cutoff of `1e-12`, which fails to find the two intersections
in `shallow-secant`.

## Differential verification

The pinned test corpus has no dedicated executable entry for these four
utility routines. The comparison runs through standalone probes.
