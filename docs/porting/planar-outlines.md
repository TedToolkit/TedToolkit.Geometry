# Rectangles and regular polygon outlines

`PlanarGeometry.TryCreateRectangle(center, length, width, out edges)`
creates four `LineSegment3d` values in a plane parallel to world XY.
Length runs along X and width along Y. The sequence starts at the
lower-left corner and follows the positive X edge first.

`PlanarGeometry.TryCreateRegularPolygon(center, sideCount, radius, out edges)`
starts on the positive X radius of the circumscribed circle and advances
counterclockwise. The last edge ends at the stored first vertex, so adjacent
edges share exact endpoints across the seam. The pinned factory computes
the last point at an angle of approximately `2π`, which can leave a small
gap in the stored outline.

Both factories require positive dimensions. The rectangle corners and the
polygon's bounding extents must fit within the native coordinate range
`[-1e18, 1e18]`. Every edge must have a finite representable length of at
least `1e-12`. A failure returns `false` and an empty array. Results are
newly constructed arrays, so a failed call leaves earlier results intact.
In SMLib, the factories append to an existing array and remove the edges
appended by a failed call. The C# segment parameter interval is `[0, 1]`.

## Verification

[`OutlineTests`](../../tests/TedToolkit.Geometry.Tests/PlanarGeometryTests/OutlineTests.cs)
ports one TUnit method each for `TestSmCreateRectangle` and
`TestSmCreateRegularPolygon`. The cases cover the valid edge counts,
collapsed edges at large offsets, NaN, infinity, and preservation of the
previous successful result.
