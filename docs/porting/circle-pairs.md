# Circle-pair intersections

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_CircleCoPlanarCircleIntersect` | `Circle3d.TryIntersectProjectedCircle` |
| `smgu_SphereCircleSphereCircleIntersect` | `Sphere3d.TryIntersectSections` |

Both operations write zero, one, or two points into a caller-provided span.
They report coincidence separately and leave unwritten entries untouched.

## Projected circle pairs

The circles must have parallel or antiparallel normals. The second center is
projected to the first circle's plane. For two crossings, the center line and
the triangle formed by both radii determine the intersection chord. The
implementation factors the altitude calculation to avoid squaring the radii.
The point on the side of the center delta crossed with the first normal comes
first.

The tolerance is a distance in the projection plane. The displacement between
centers plus the absolute difference of the radii is the Hausdorff distance
between the circumferences. The managed operation uses that combined distance
to classify coincidence, including exact coincidence at zero tolerance. The
pinned code checks the terms separately and reports one point at the center
for exact coincidence at zero tolerance. Two radius-zero circles within
tolerance return one representative point.

Exact and tolerated tangent cases use the midpoint of the closest radial
points. The managed solver picks internal or external tangency from the side
lengths. This keeps the result independent of translation, unlike the pinned
internal-tangent witness. In the distinct-crossing cases, it uses the signs
of the triangle gaps to retain both points even when the chord is short or
the circles are uniformly small.

## Spherical sections

The API takes a sphere and two planes. Each plane defines a circular section
whose center and radius are derived from its signed distance to the sphere
center. A tangent plane produces a point section. A plane outside the sphere
produces an empty section.

For two nonparallel planes the solver intersects their line with the sphere
in coordinates relative to the sphere center. The pair is returned in
descending position along the cross product of the ordered plane normals.
Floating-point distances within eight double-precision machine epsilons of
the sphere radius use the contact calculation. For touching or disjoint
sections the solver compares the four pairs of extrema in the plane spanned
by the section normals. A pair within tolerance returns its point on the
first section. The pinned loop checks one pair twice and omits another,
which can miss a true tangency or a tolerated near miss. Two more fixtures
record cases where the pinned sphere-line tolerance or discriminant
discards both crossings on a small sphere.

For parallel planes, coincidence of two non-point sections uses the
Euclidean combination of the axial gap and radius difference. This distance
detects separated sections near a pole even if their planes are close.
A pair that includes a point section and meets the tolerance returns one
representative on the first section.

The related upstream `smgu_CombineTolerantCircleIntersections` is an
unimplemented stub that returns `SM_ERR`.

## Differential verification

The pinned corpus has no dedicated executable entry for these two utilities.
The standalone probes provide their regression coverage.
