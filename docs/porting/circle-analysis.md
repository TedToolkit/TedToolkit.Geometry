# Circle analysis and tangent arc fitting

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_CircleFindSilhouettePoints` | `Circle3d.TryGetParallelSilhouette` and `TryGetPerspectiveSilhouette` |
| `smgu_CircleCircleApproxMaxGap` | `Circle3d.TryEstimateMaximumGapTo` |
| `smgu_BestFitCircleFromPointsTangents` | `CircularArc3d.TryFitFromTangents` |

## Geometric silhouette points

Parallel projection returns the antipodal pair perpendicular to the
projected direction. The first point is on the side of the circle normal
crossed with the direction. Direction magnitude has no effect on the query.

Perspective projection first drops the eye onto the plane. A projected eye
outside the circle defines two tangent points, ordered by positive and then
negative rotation about the normal from the direction toward the eye. The
result satisfies both the circle equation and the perpendicularity of the
contact radius to the eye ray. The pinned code rotates a direction pointing
away from the eye and rotates and scales the circle origin. The fixtures record
the resulting native points separately. Point circles and configurations with
fewer than two distinct tangent points return false.

## Sampled maximum gap

For 45 uniformly spaced angles on the first circle, the solver projects each
sample onto the second circle's plane and finds its nearest radial point.
The maximum of those distances is the reported gap. The first circle's normal
sets the sampling frame, as in the native routine. If a sample projects to the
second center, any point of the second circle minimizes the distance and the
solver uses the X axis of the frame constructed from its normal.

This is a directional estimate. The exact directed maximum exceeds the
sampled maximum by at most `2 * radius * sin(pi / 90)`, the distance from any
source point to its nearest sample. The bound follows from the triangle
inequality for distance to the target circle.

The pinned function omits the first center in its sample points and leaves
the scalar result at the undefined sentinel. The C# result incorporates both
centers and returns the distance with the associated points, including a
zero gap.

## Approximate tangent fit

The primary path constructs radial lines perpendicular to the two tangents.
It projects the first radial line's closest point onto the chord bisector in
the tangent plane, following the pinned fit. The bisector enforces equal
distances to the two endpoints. With parallel tangent lines the solver tries a
semicircle whose diameter is the chord. Calculations use chord-relative
coordinates. The start direction orients the frame and the sweep traces
forward to the second point, including for major arcs.

The angular tolerance is in radians and applies to both endpoint tangent
lines. An end tangent can be given in either orientation. The managed solver
uses the endpoint geometry in the fitted frame even when the radial lines
are skew or have equal closest parameters. The pinned equal-parameter path
can return a circle that omits an endpoint, and its general and parallel paths
can accept tangents that exceed the specified tolerance.

## Differential verification

The pinned corpus has no dedicated executable entry for these three utilities.
The standalone probes provide their regression coverage.
