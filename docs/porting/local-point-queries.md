# Local point queries

`BSplineCurve.SolveLocalPoint` and `BSplineCurve.SolveLocalSpatialDirectedPoint`
start from a finite parameter, clamp it to the closed search interval, and
return the accepted point or null. The source parameter and knot side identify
the same spatial point even when a knot has distinct limits. A stationary
interval can contribute the point at the starting parameter. Use the global
queries to enumerate other branches or return solution intervals.

| SMLib operation | C# objective | Acceptance |
| --- | --- | --- |
| `SM_SO_MINIMIZE`, `SM_SO_MAXIMIZE` | `Closest`, `Farthest` | A local distance extremum, including a bounded endpoint reached by iteration. |
| `SM_SO_NORMALIZE` | `Normal` | A stationary distance, including a stationary endpoint. |
| `SM_SO_INTERSECT` | `Intersect` | A local drop within the model-space tolerance. |
| `SM_SO_AT_DISTANCE` | `AtDistance` | A local point at the prescribed Euclidean distance, subject to the distance tolerance and rounding of the evaluated point. |
| `SM_SO_3D_SIGNED_DIRECTED_MINIMIZE` | `SignedMinimum` | A local transverse approach within tolerance, reported with its signed longitudinal distance. |
| `SM_SO_RAYFIRE` | `Ray` | A qualifying local transverse approach at or ahead of the ray origin. |

Closest, farthest, normal, and intersection solve for the dot product of the
point displacement and curve tangent. The curvature term is limited in the
Newton step as in SMLib. The at-distance operation solves for the parameter and
three squared displacements, with the public distance supplied in model units.
The spatial operations iterate on the transverse displacement using the normalized
projected tangent and report distance along the normalized input direction.
