# Plane intersections and point-set spheres

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_IntersectTwoPlanes` | `Plane3d.TryIntersect(other, out line, out coincident)` |
| `smgu_IntersectThreePlanes` | `Plane3d.TryIntersect(second, third, out point)` |
| `smgu_SphereFrom4Points` | `Sphere3d.TryCreateThroughPoints(first, second, third, fourth, out sphere)` |
| `smgu_BoundingSphereFromPointSet` | `Sphere3d.TryCreateEnclosing(points, supportIndices, out sphere, out supportCount)` |

## Plane intersections

The two-plane intersection uses the ordered cross product of the unit normals
for the line direction. It picks the line origin halfway between the projections
of the plane origins onto that line. The three-plane intersection solves the
three normal equations for a single point. A squared normal length within
`1e-12` of one passes validation. The native near-parallel and determinant
tolerances are retained. `PseudoBox3d.DistanceTo` uses the shared intersections
to project onto edges and corners.

Coincidence uses the absolute values of both plane offsets with the native
coordinate-scaled tolerance. The pinned signed comparison reports coincidence
for some separated planes with opposing normals. The fixture
`planes.opposed-offset` records that result and checks the managed separation.

## Spheres

The four-point construction solves the three perpendicular bisectors relative
to a sample in normalized coordinates. It reports failure for numerically
coplanar inputs. The enclosure returns up to four original indices into the
provided point span. The support can vary with the point order.

The enclosure implements the support search described in the native source. It
starts with one point. An outside sample triggers a search over subsets of the
current support and the sample. It takes the smallest candidate that contains
those points and rescans the input. The exact radius increases at each update.
The managed calculation uses normalized coordinates and a roundoff allowance
of 32 double-precision machine epsilons times one plus the normalized radius
for inside tests. It computes the final radius from the farthest input point
after rounding the center to world coordinates.

The pinned code starts with the first pair and skips the support search because
its loop condition is false at entry. Eight fixtures record a point outside
the returned native sphere. A ninth records two native indices for coincident
samples, for which the managed API returns one. A native singleton falls through
into the first-pair access, so the singleton fixture runs only on the managed
side.

The pinned test corpus contains no entry for these four routines. The
standalone probes provide the regression coverage for this slice.
