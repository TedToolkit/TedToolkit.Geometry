# Coons patches with transverse derivatives

The `BSplineSurface.CreateCoonsPatch` overload that takes four
`CoonsBoundary` values adds transverse first-partial fields to the
four polynomial boundary curves. Each field is a polynomial spline
whose XYZ coordinates are vectors. A bottom or top field specifies
the partial in increasing V. A left or right field specifies the
partial in increasing U. The field and its boundary run in the same
direction and use the same parameter.

```csharp
var patch = BSplineSurface.CreateCoonsPatch(
    new CoonsBoundary(bottom, bottomPartialV),
    new CoonsBoundary(top, topPartialV),
    new CoonsBoundary(left, leftPartialU),
    new CoonsBoundary(right, rightPartialU));
```

## Supported corner patches

`BSplineSurface.CreateCoonsCornerPatch` takes a spatial boundary and its
`CurveOnSurface` trace for each of the four sides. Each pair runs in the
same direction, increasing along the patch axis. The patch lies on the
unit square. One collapsed side can omit its support.

```csharp
var patch = BSplineSurface.CreateCoonsCornerPatch(
    new CoonsCornerSide(bottom, bottomTrace),
    new CoonsCornerSide(top, topTrace),
    new CoonsCornerSide(left, leftTrace, IsFaceSide: true),
    new CoonsCornerSide(right, rightTrace, IsFaceSide: true));
```

The constructor fits the transverse fields from adjacent boundary tangents.
It compares ordinary refinements at common stations and projects the
control rows beside each supported boundary. With four supports and a
marked side, it also tries a face-sided twist and optional refinement
toward the corners. Every accepted face-sided candidate has a whole-seam
normal-angle proof within the smaller of the requested tolerance, the
native tangency limit, and the ordinary patch's largest proved seam-angle
lower bound. If no candidate qualifies, the constructor returns the
ordinary patch. [Pinned Rust observations](../../tests/Reference/coons_corner_refinement.solidcore.json)

`BrepPrimitives.CreateCoonsCornerSheet` uses the original curves and
their intervals as the sheet edges. It certifies their deviation from
the patch's four isocurves and represents an exact collapsed side as
a singular trim. `ExactRoundBuilder.TryClosePreparedCoonsCorner` takes
the four opening edge IDs from a retained shell. The edge directions
agree with the same patch axes as the sheet constructor. Each edge supplies
its incident support and UV trim. The operation publishes a result when
all four seams close and the resulting body is one manifold solid.

`ExactRoundBuilder.TryClosePreparedTriangularCorner` fills an opening
with three edges in head-to-tail order. It collapses the upper patch side
to the vertex whose two incident chords are closest in length. Ties use
the first vertex in rim order. A caller with a known apex can pass its
vertex ID and a point on a retained face that supplies the tangent plane
at that apex. The resulting face uses three original edges and one
singular trim. [Pinned Rust triangular corners](../../tests/Reference/prepared_triangle_corner.solidcore.json)

`ExactRoundBuilder.TryClosePreparedMixedCorner` takes a four-edge mixed
round opening and the IDs of the portions that lie on the original edge
and its extension. Both portions must be consecutive on one retained
face loop. The constructor rejoins them, certifies the replacement UV
trim and closes the resulting triangle in one operation.
[Pinned Rust mixed corners](../../tests/Reference/prepared_mixed_corner.solidcore.json)

`ExactRoundBuilder.TryGetMixedCornerSideRoles` takes the two round edges
on an unrounded three-edge corner. It identifies the round that crosses
the side edge and the one that crosses its continuation. At a tangent
side the adjacent face corner supplies the choice.
[Pinned Rust side roles](../../tests/Reference/mixed_corner_side_roles.solidcore.json)

`ExactRoundBuilder.TryPrepareMixedCornerSupport` continues the original
face shared by the side edge and the crossing round. The extending
round supplies the size. Use its larger constant radius, chord distance,
or the radius law at the original corner endpoint. The requested
distance is 7.5 times that value, with tangent continuation on all
natural sides. The result provides the extended support and leaves the
original body available for subsequent rail queries.
[Pinned Rust extensions](../../tests/Reference/mixed_corner_support_extension.solidcore.json)

`ExactRoundBuilder.TryFindMixedCornerExtendedRailIntersection` intersects
the bounded extending round with that continued support. It chooses the
longest section and checks its endpoints in order against the original
trimmed face of the round. The result carries the section and both UV
curves for later topology preparation.
[Pinned Rust rail intersections](../../tests/Reference/mixed_corner_rail_intersection.solidcore.json)

## Supported corner fans

`BSplineSurface.CreateNSidedCornerPatches` fills a loop of five or more
boundaries with one patch per loop vertex. Supply the spatial curves and
their UV traces in head-to-tail order. The constructor aligns neighboring
normal senses and fits a transverse field on each support.

`BrepPrimitives.CreateNSidedCornerSheet` certifies the fitted boundary
halves and radial seams and shares the common radial edges in the B-rep.
Its bounds refer to the prepared polynomial boundaries, including cases
where a rational input has first been approximated. [Pinned Rust observations](../../tests/Reference/supported_corner_fan.solidcore.json)

Set `CoonsCornerSide.PreserveBoundaryCurve` when the sheet must keep the
original spatial curve. Each half keeps its original spline degree and
parameter interval. The constructor checks each preserved half against
the corresponding patch isocurve before publishing the sheet.

`ExactRoundBuilder.TryClosePreparedNSidedCorner` takes the selected rim
edges in head-to-tail order. It reads their supports and UV traces, splits
the retained edges at their parameter midpoints, then sews the resulting
fan to the shell. Each sewn UV trim uses its spatial edge's parameter
interval. The input shell is reusable after either success or failure.
[Pinned Rust boundary halves](../../tests/Reference/eased_corner_fan.solidcore.json)

`ExactRoundBuilder.TryClosePreparedCorners` accepts several rims from one
shell and sews them together in one operation. Each rim is in traversal
order. A three-edge rim uses the chord-based apex selection. For a
four-edge rim, the first two edges run along the lower and right patch
sides. Rims with five or more sides use a supported fan.
The operation checks that every retained rim edge meets its own fill and
that the complete result is one manifold solid.
[Pinned Rust closure](../../tests/Reference/prepared_corner_closure.solidcore.json)
