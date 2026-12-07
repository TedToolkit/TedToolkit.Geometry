# Linear-radius rounds around a planar polygon

`ExactRoundBuilder.TryRoundEdgesWithLinearRadius` rounds selected edges
around a shared planar cap of a convex solid. The two caps have the same
number of sides and are connected by planar quadrilaterals. The adjoining
sides can be inclined. Each `LinearRadiusEdge`
supplies an input edge ID and radii in that edge's start-to-end order.
Selected edges can be adjacent or separated along the perimeter. The output
retains the clipped planes and adds one exact cone or cylinder envelope per
selected edge.

The top contact rails of two adjacent bands meet at the radii dictated by
their laws at the intersection. For each band, let `δ` and `d` be inward
distances to its side plane and the common face, `μ` the dot product of their
inward unit normals, and `s` the coordinate along the source edge. For law
`r(s)` with slope `k`, the visible envelope satisfies
`δ + d + sqrt(2 (1 + μ) (1 + k² (1 − μ)/(1 + μ)) δ d) = (1 − μ) r(s)`.
The depth and the signed distances to both side planes determine the model
point and the stations on both source edges. At an oblique corner, each edge
station depends on both side distances. Moving the same-side term to the
left gives two linear rail equations at zero depth. The solver traces their
shared curve in square-root distance coordinates to keep its tangent resolved
at the planar contacts.

The supports of the two end cuts follow the original side planes. Cutting along
the cone generators gives exact rational conic arcs. When the junction ends on
one side plane before it reaches the other, the band that crosses the first
side plane keeps its conic arc from the junction to the original side edge.
The straight contact rails use rational parameter curves when the end cuts
change the surface's parameterization along the rail.

A zero radius can close a band at its original vertex. Two tapers whose cuts
meet at a shared zero-radius corner reuse the same vertex. When the adjacent
band has a positive radius at that corner, the shared trim clips the tapered
band before its tip. The adaptive tessellator can use constrained UV
triangulation when the resulting sides cannot form a matched grid.

Each junction uses one spatial spline and two parameter curves with matching
knots. A Bernstein bound checks the gap on each envelope over every span.
The operation checks the longitudinal clearance between the two end trims of
every band. For nonadjacent selections, a separating axis between the positive
control hulls certifies that their cuts remain disjoint throughout the depth.
A missing bracket, insufficient clearance, or a trim beyond the available
span causes the operation to return false.

The pinned WR-300 probe checks two and four edges of an orthogonal box, two
adjoining edges with 15°/15° and 12°/19° side inclinations, two and four edges of
a 15° trapezoid, and every edge of triangular and pentagonal prisms. TUnit
compares rail stations, vertices, topology counts, measures, and welded meshes.
It verifies both envelope equations along the junctions, checks the trim lift
on each face, integrates the union of the individual cuts independently, and
reopens the solids through AP242. Separate regressions cover every underside
selection on a noncubic box and overlapping nonadjacent cuts.

Variable-radius junctions joining three source edges at a corner and nonlinear
laws on multiple source edges remain open.

## Junctions with a pre-existing cylinder round

`ExactRoundBuilder.TryRoundEdgesWithLinearRadius` also accepts a single
straight edge ending at the quarter cylinder of an otherwise rectangular box.
The edge must be perpendicular to the cylinder axis. Both supplied radii
belong to the endpoints of the current, shortened edge. The slope on that
interval also governs the envelope beyond the cylindrical contact.

On a box with an edge that runs into an existing corner round of radius `R`,
the cylinder footprint gives axial offset `2 R q/(1 + q²)` and side inset
`2 R q²/(1 + q²)`, where `q` is the tangent of half the angle from the side
contact. The linear law and the cone envelope give a quadratic in the square
root of the depth at each `q`. This chart stays regular at the side contact,
where the inset vanishes. The same Bernstein bound used for the perimeter
junctions certifies each span of the shared edge against both parameter curves.

If the cone reaches the top face inside the cylindrical arc, the remaining
section of that arc stays in the top face boundary. If the cut extends across
the full cylinder, the end plane carries an exact conic arc from the junction
to the top rail. When the contacts coincide, they share one B-rep vertex.

The pinned WR-300 retry cases start from a 60 × 40 × 20 box with one vertical
edge rounded to radius 5. A second round runs along the shortened top edge.
TUnit compares the source and five resulting solids with the pinned Rust
implementation, including reversed edge traversal. It checks the shared trim
lifts, law-radius contacts, section-integrated volume, and AP242 round trips.
Both tessellators produce closed welded meshes with matching area and volume
within the sampling tolerances. Additional cases cover coincident contacts
and a reflected input.
