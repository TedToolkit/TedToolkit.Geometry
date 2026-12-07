# Point-set fitting

| Native operation | Managed API |
| --- | --- |
| `smgu_BestFitPointToPoints` | `PointSetFitting.TryFitPoint` |
| `smgu_BestFitLineToPoints` | `PointSetFitting.TryFitLine` |
| `smgu_BestFitPlaneToPoints` | `PointSetFitting.TryFitPlane` |
| `SmPointSetType` and fit output arguments | `PointSetKind` and `PointSetFit3d` |

## Classification and results

All three fits report the centroid and maximum sample distance from it.
The line and plane fits return this centroid result for empty and
point-sized point sets, with an absent line and plane and zero model
residual. The plane fit retains a line when the maximum line residual
satisfies the tolerance. Otherwise it returns a plane normal through the
centroid, including for scattered samples. The comparison with tolerance
is inclusive. Invalid coordinates, invalid tolerance, or an unrepresentable
result give `false` and the default result.

The centroid sums offsets from the first sample, with an incremental mean
when that offset sum overflows. This preserves a small spread at a large
coordinate offset and also supplies the centroid for
[fixed-normal plane bounds](planar-geometry.md). The point radius and line
distances use scaled Euclidean norms.

## Least-squares directions

The line and plane share the symmetric eigensystem of the centered scatter
matrix. Dividing each centered offset by the point radius leaves the
directions unchanged and keeps small point clouds above the eigensolver's
absolute threshold. The line tangent maximizes projected variance and
minimizes the sum of squared perpendicular distances. The plane normal
minimizes projected variance and the sum of squared normal distances.
The largest-magnitude component of each reported direction is made
nonnegative, with ties resolved in X, Y, Z order.

The pinned line routine builds a matrix with a complementary diagonal and
selects its largest eigenpair. This can select a perpendicular tangent even
for a straight line along a world axis. The managed fit uses the largest
eigenpair of the scatter matrix itself. This restores the least-squares
objective and allows the plane fit to recognize its linear fallback.

The pinned plane routine takes the maximum signed distance in the
direction of the returned normal. The managed fit takes the maximum
absolute distance, so the classification is invariant under normal
reversal. One asymmetric fixture has native gap `0.0625` and maximum
absolute gap `0.375`, with tolerance `0.125`.

Independent checks validate the centroid, maximum residuals, unit
directions, and the least-squares objective against the two analytic
extrema on the perpendicular subspace. The reported axes are compared
without regard to sign. The residual comparisons scale their tolerance
by the centroid radius. Additional managed checks cover finite averages
and residuals when raw sums or squared distances overflow.

The pinned corpus has no dedicated executable regression entry for these
three routines. Their verification runs through the standalone probes.
