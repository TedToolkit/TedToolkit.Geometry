# Planar region grouping

`CurveLoops.TryGroupPlanarRegions(curves, ordering, out regions)` takes
the original curves and the loop and plane data returned by
[`CurveLoops.TryOrder`](curve-loops.md). It returns the curve uses grouped
by region, the source loop indices, and the signed area of each projected
polyline. In each region the outer loop comes first and runs
counterclockwise about the supplied plane normal. Its immediate holes
follow in clockwise order. The input curves and their traversal metadata
are preserved.

The operation tessellates each traversal with a 15° tangent criterion
and a minimum of two segments per curve. It projects the polylines to
the common plane and estimates signed areas. The smallest enclosing
loop is each contour's parent. Even depths form outer boundaries,
including islands. Odd depths form holes that belong to their immediate
parent. Independent outer loops are emitted in descending absolute area,
with original loop order breaking ties.

Winding numbers classify projected vertices and segment midpoints.
Point contacts between separate loops are allowed. Crossed boundaries,
overlapping segments, and self-intersecting projected loops return
`false` with a null result. Containment and crossing tests operate on the
projected polylines, with the supplied distance tolerance applied to their
boundaries. Areas are estimates from those polylines.
