# Directional enclosures

| Native operation | Managed API |
| --- | --- |
| Constructor, assignment, `ReSet`, `AddVector3d` | Value semantics, `Empty`, constructor from a direction, and `Include` |
| `GetPolarBoxState`, `GetBasis`, `GetDomain` | `Kind`, `TryGetBasis`, and `AngleBounds` |
| `ComputePolarCoord`, `EvaluateNormalized` | `TryProject` and `EvaluateNormalized` |
| `GetBoundaryVectors`, `GetPolarArea`, `ExpandAbsolute` | `CopyBoundaryDirections`, `SolidAngle`, and `Expand` |
| `Union`, `Cross` | `Union` and `Cross` |
| `AreEqual`, `IsContainedBy`, `AreDisjoint` | `HasSameDirections`, `IsContainedBy`, and `IsDisjointFrom` |
| `IsDisjointWithCone`, `IsPerpendicularDisjointWithCone`, `HasPerpendicularToVector` | `IsDisjointFromCone`, `IsPerpendicularDisjointFromCone`, and `HasDirectionPerpendicularTo` |
| `HasLargerSpan` | `HasLargerSpanThan` |
| `TestTransform`, `AssertValid` | `HasConsistentProjection` and `IsValid` |
| `Dump`, native type identifiers, `Draw` | .NET value formatting and type information. Display-list generation is outside the kernel scope. |

## Angular coordinates

Let `P` be the pole and `A`, `B` the first and second rotation axes. Project the
direction into the plane normal to `A` to obtain U and the plane normal to
`B` to obtain V. Measure the signed angles from `P` in radians. A positive
U points toward −B, and a positive V points toward +A. A vanishing projection
has angle zero. Projections whose cosine is within `1e-12` of either extremum
snap to zero or to signed π.

For a region, the normalized parameters interpolate across both angular
intervals. The reconstructed vector is the unit direction of
`cos(U) P − sin(U) B + sin(V) cos(U) / cos(V) A`. Either cosine at or below
`1e-12` yields the zero vector. An arc uses U alone and returns its two
endpoints. A point returns its pole. Region corners are emitted in
`(0,0), (1,0), (1,1), (0,1)` order.

## Inclusion and enclosure queries

The first effective direction sets the pole. An optional unit axis seeds
the second basis vector on that inclusion. Later inclusions widen the domain,
promote its classification, or yield the full sphere. Arc expansion widens
U. Region expansion widens both intervals. An active endpoint at or beyond
`π − 1e-12` in magnitude makes the enclosure unbounded. Solid angle is the
spherical excess of the region in steradians or `4π` for the full sphere.

Union starts at the mean direction of the poles and includes both boundaries.
The managed overload defines union with the empty enclosure as the identity.
The native routine assumes initialized inputs. Cross includes nondegenerate
pole and boundary cross products. Containment projects boundary directions,
and separation uses the two-sided enclosures, with an inconclusive test
returning false. Span comparison follows the native angular diagonal and
state rules. When only the right operand is unbounded, a left-hand arc or
region compares to the right operand's retained angular diagonal.

When the first angular interval becomes narrow enough, the pinned SolidCore
transition to an arc rotates the basis and maps `(U, V)` to `(V, -U)`.
Arc evaluation then spans the former V interval. The remapped second interval
is retained for direction membership and for later promotion back to a region.
`Expand` also accepts signed offsets. An arc retains its interval when an
inset would reverse it, and a region retains the signed endpoints.

## SolidCore comparison

The pinned [polar-box probe](../../tests/Reference/SolidCore/src/polar_box_transitions.rs)
and [TUnit tests](../../tests/TedToolkit.Geometry.Tests/PolarBox3dTests/SolidCorePolarBoxTests.cs)
exercise the state progression, seeded and unseeded arc collapse, collapse
after a nonzero interval has been contracted, promotion back to a region,
and the inset rules for arcs and regions.
