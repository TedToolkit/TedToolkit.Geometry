<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Geometry and topology

This guide adapts the [SMLib overview](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/.agents/docs/OVERVIEW.md)
and [topology notes](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/.agents/operations/dev_topology.md)
for Geometry. Consult the [porting plan](porting/README.md) for implementation status.

## Parametric geometry

A curve maps one parameter to a point. A surface maps an ordered pair `(u, v)` to a point.
Analytic representations keep their defining data, such as a plane frame or a cylinder's
axis and radius. A B-spline uses a degree, a knot vector, and control points for each
parameter direction. A NURBS representation adds a weight at each control point.
For an expanded curve knot vector, the active domain starts at the knot indexed
by the degree and ends at the knot indexed by the control-point count.
Unclamped ends can have knots outside that domain.
An interior knot of multiplicity degree plus one can have different left
and right positions. A split at the break keeps each position in its own piece.

`HomogeneousBSplineCurve` stores each control as the numerator coordinates
and an explicit weight. Zero-weight controls can carry a nonzero numerator.
The homogeneous curve remains defined at a zero evaluated weight. Cartesian
evaluation reports a projection failure at that parameter. The everyday
`BSplineCurve` uses Cartesian controls and optional positive weights.
[Homogeneous curve control nets](porting/curve-homogeneous.md) describes conversion.

Derivatives are taken with respect to the supplied parameters. A first derivative gives
both direction and rate. A stationary point has a zero derivative. At a knot where the
two one-sided derivatives differ, the evaluator's span convention determines the result.
Spline surfaces can choose each axis's knot side independently and evaluate
partials through either separate axis orders or a combined order.
[Mixed surface derivatives](porting/surface-derivatives.md) describes the result layout.
[Curves on surfaces](porting/curve-on-surface.md) compose a UV spline with the
surface and differentiate along the original curve parameter.
[Cross-boundary derivative curves](porting/surface-boundary-derivative.md) store
the first partial on a parameter boundary as a spline over the varying parameter.
[Surface boundary replacement](porting/surface-boundary-replacement.md) blends
homogeneous displacement into an inward band while preserving the parameter rectangle.
[Surface grid fitting](porting/surface-grid-fitting.md) fits the U sample lines
and then the V sample lines with shared spline bases.
[Point-cloud surface shaping](porting/surface-cloud-shaping.md) projects
spatial samples onto a supplied surface and fits displacements while retaining
the boundary and any specified transverse partials.
[Derivative-constrained shaping](porting/surface-derivative-shaping.md)
solves for control motion from requested changes to positions and mixed
partials at specified parameters.
[Boundary-constrained fitting](porting/surface-boundary-cloud-fit.md) builds
that initial surface from four boundary curves and optional transverse fields.
[Surface parameter extension](porting/surface-parameter-extension.md) preserves
the source parameterization, with continuation, reflected, or ruled edges.
Extended evaluation wraps across smoothly closed seams.
[Surface distance extension](porting/surface-distance-extension.md) estimates a
common exterior parameter from cross-section lengths for each selected edge.
[Surface offsets](porting/surface-offset.md) use the oriented unit normal
for displacement and its second partials to choose the free-form sampling
density. Rotational and extrusion profiles can be offset before rebuilding
the surface.
The cross product of surface partial derivatives describes the local surface orientation
where those derivatives are linearly independent.
At a collapsed boundary, a [spline-surface normal](porting/surface-normals.md)
can follow the local limiting direction or average nearby directions along an isocurve.
The first and second fundamental forms determine [surface curvature](porting/surface-curvature.md).
Normal-section curvature is signed relative to the oriented surface normal.
Curvature samples pair model-space points with curvature vectors. A curve uses
its first two derivatives, and a face isoparametric line uses its surface
normal and the corresponding second partial. Closed B-rep edges sample their
shared endpoint once. A station with a vanishing tangent or surface normal
is skipped.
The Ops entry points accept portable curve and B-rep records and request
between 2 and 2,000 stations. Analytic circle and ellipse intervals are
expressed in radians. Their stations use the generated quadratic rational
arc parameters. Authored spline supports retain their own parameters.
Face-side and principal-curvature queries project onto the original support
rectangle. The side uses signed separation along the primary face normal.
The principal curvatures are convex-positive in that orientation and a
singular pole has no principal frame. The Ops batch query first finds the
nearest point lying within a face's trims, then evaluates the winning face's
curvature there.
Seam continuity measures the distance between two projected feet and the angle
between their oriented normals. It compares normal curvature and its first two
arc-length derivatives in the direction across the seam. These derivatives use
surface partials through fourth order. Sampling carries both UV feet forward
as projection seeds and retains each station's fraction of the full edge.
A seam angle comparison samples the whole interval and uses finer grids near
both ends, folding the angles into the acute range. The Ops report records
the first worst station for each measure, the highest consecutive order
within the caller's limits, and the separate whole-edge G1 certificate.
[Local surface shape](porting/surface-shape.md) describes bending along the
chosen parameter axes and resolves spatial tangent directions as UV coefficients.
[Spline-surface knot continuity](porting/surface-continuity.md) uses the one-sided
isocurves and surface normals to classify knot lines and bound continuous regions.
[Spline-surface poles](porting/surface-singularities.md) represent collapsed
boundary sides with their positions and singular parameter directions.
[Spline-surface seams](porting/surface-seams.md) identify opposite boundary
parameters by checking closure and the local model-space gap.
[Spline-surface degeneracy](porting/surface-degeneracy.md) samples a parameter
rectangle to classify point-sized or curve-like geometry and identify flat corners.
[Spline-surface planarity](porting/surface-planarity.md) compares the whole
control net with a candidate plane. A separate point query checks local curvature.
[Control-net bounds](porting/surface-control-net-bounds.md) provide an enclosure
of the full polynomial or positive-weight rational surface in world or basis coordinates.
[Partial control-net statistics](porting/surface-control-net-statistics.md) select
the controls of the overlapping spans and measure their bounds and directional variation.
[Full control-net variation](porting/surface-control-net-variation.md) combines
control polygons and sampled surface diagonals for chord-height and turn estimates.
[Sampled surface variation](porting/surface-sampled-variation.md) uses a grid
of evaluated positions over a UV rectangle to estimate the same quantities.
[Surface normal bounds](porting/surface-normal-direction-bounds.md) estimate
the angular range of the normal field in a polar box.

## Boundary representation

A B-rep connects geometric entities through topology. A vertex has a position, an edge
has a curve or a degenerate representation, and a face refers to a supporting surface.
Faces form shells, and the kernel uses regions to describe portions of space as well as
their boundaries. A topology entity can have several oriented uses. Those uses carry
incidence, traversal direction, and the face-side placement of a boundary.

`Brep.GetFaceNormalAngleEnclosure` bounds the angle, in radians, between a
reference direction and the oriented normals of a trimmed face. A proved UV
rectangle bounds the trim region. Spline bounds use normal cones on its knot
pieces. Certified analytic supports use cones over a spatial ball. The face ID
overload resolves the outward use of a solid and the primary use of a sheet.
An upper angle below π/2 proves local transversality to the direction. A bare
spline pole or a ball that reaches a support's axis can leave the query
inconclusive.

`BrepRegion.IsExterior` identifies the unbounded region. `BrepRegion.IsVoid`
also identifies bounded cavities. In a closed [planar path sweep](porting/planar-path-sweep.md),
an inner shell can bound a material region on one side and a cavity on the other.

A trim loop restricts the parameter-space region of its face. The same edge can have
different parameter-space curves on its adjacent faces. At a periodic seam it can have
two uses on one face, with distinct placements in that face's parameter domain.
Validation checks connectivity and orientation as well as agreement between the 3D
edge, each face-side curve, and the corresponding vertices within the applicable
local tolerances.

[Planar B-rep primitives](porting/planar-brep.md) provide the first read-only
topology snapshots, with exact spatial edges and matching parameter-space curves
for a rectangular sheet or disk.
[Solid boxes](porting/solid-boxes.md) add bounded regions and share face
geometry between the enclosing solid and the surrounding exterior. A full
cylindrical wall has two uses of one seam edge, with a trim on each side
of the UV domain. Its annular caps have an outer loop and a hole.
[Conic solids](porting/conic-solids.md) add a singular UV trim at a cone
apex. Every point on that trim maps to the shared apex vertex. Use
`Brep.GetLoopTrim` to traverse the entire UV boundary, including the span
collapsed at the apex.
[Toroidal bodies](porting/torus.md) share both opposite pairs of UV edges
and use one topological vertex at the seam crossing. The horn and spindle
forms preserve this incidence even where the support has a singularity.
[Spherical solids](porting/sphere-solids.md) use either two collapsed pole
trims on one periodic face or four nonsingular spherical charts joined by
six circular edges. The regions share the same face geometry with
opposite oriented uses.

### Spatial queries and round supports

Use `Brep.CreateSpatialIndex()` or `PolygonBrep.CreateSpatialIndex()` for repeated
box queries against one immutable snapshot. `FindVertices`, `FindEdges`, and
`FindFaces` return IDs whose tolerance-padded bounds touch the query. Each result
follows topology order. Face and edge bounds are conservative candidates for
subsequent geometric queries. Build a new index after editing or transforming
the body.

`Brep.GetRoundSupportExtensions()` identifies which planar supports of a straight
concave edge can be continued for a round of a given radius. Each result supplies
the local frame, the slab outline, its depth, and the slopes set by the end
planes. Use `GetPastEdgeOutline()` to obtain the footprint on the adjoining
material side, limited to the slab.

`BSplineCurve.RecognizeFilletSection()` samples a rib and reports its shape,
chord, and available circle radius. `BSplineSurface.RecognizeFillet()` checks the
end ribs and interior knot ribs of one rail direction. It reports a constant
radius, constant chord, or variable measure. The optional radius range is an
estimate based on the rail separation extrema.

`Brep.RecognizeFilletFace()` compares the outer-loop edge midpoints with the
surface's opposite isoparametric rails. Options control sampled tangency,
manifold incidence, and radius range estimation. The result gives the eligible
directions and the ordered rails for the selected direction. A face with valid
rails can still have an unclassified rib shape. Use the same query on a portable
body through `BrepOperations`.

`ProceduralBlendSurface3d.CreateOffset()` moves a constant-radius rolling-ball
round along its chart normal. A rebuilt round keeps its leader, contact seeds,
and parameter map, and carries the displaced supports and certified spline form.
`OffsetCollapses()` reports whether the ball radius reaches the collapse
threshold. Higher-order sections and radius laws use an `OffsetSurface3d`
whose basis is the procedural definition.

`ExactRoundBuilder.CreateExactRoundOffset()` returns the form and updated
definition together for supported cylindrical, toroidal, and spherical round
charts. A collapsed round returns no surface. `Brep.OffsetSurfaces()` can
carry supported round definitions onto independent trimmed faces and through
Record conversion. A detached planar chamfer moves in its original chart,
with the old setback definition removed.

`Brep.OffsetSolid()` displaces and joins an entire closed boundary. It supports
convex polygonal solids, spheres, capped circular cylinders and frusta, and
rectangular solids whose straight rounds can be removed independently. It also
joins separate conic bosses to a convex planar base. A straight round follows
the moved supports with radius `r + distance`. When that radius reaches the
tolerance, the displaced planes meet at a sharp edge. A concave cylindrical
boss round follows the displaced plate and wall with radius `r - distance`.
The solid offset refuses a collapsed concave round.

An inward offset also handles separate convex planar bosses on a convex
planar base. When opposing displaced walls enclose no material interior,
the boss disappears and its footprint closes. A surviving boss joins the
displaced base where its temporary floor meets the base roof. A positive
branch width within the modeling tolerance can prevent the walls from being
separated. The construction covers independent footprints away from the
displaced neighboring base walls. Sewing a surviving boss uses a modeling
tolerance from 10⁻⁹ through 1.

Convex planar output faces inherit the mass attributes of their source
supports when those attributes agree. An exhausted sphere or a rectangular
inset whose opposite supports just meet or all cross returns an empty B-rep
with one exterior region. A partial crossing or a collapsed cylindrical wall
is refused. `BrepOperations.OffsetSolid()` requires a solid result and
reports complete consumption through `BrepOffsetEmptyException`.

`Brep.TryDraftSurface()` derives a replacement support for one face from a
neutral plane, a pull direction, and an angle in radians. A plane rotates about
its intersection with the neutral plane. A circular cylinder or cone retains
its axis and changes radius along the pull about the neutral circle. The result
contains the spline in the original UV chart, its analytic support, and the
inputs for reproducing the draft. A geometric refusal identifies the failed
hinge, axis, or radius requirement.

`BrepOperations.TryDraftSurface()` returns the detached support as a
`DraftedFaceSurfaceRecord`. `SurfaceConverter` can import a SolidCore draft
definition and checks the stored net against both its analytic label and the
support derived from its inputs. `DraftedFaceSurface.Transform()` and
`SurfaceOperations.Transform()` move the definition and both charts together
under a rigid motion or positive uniform scale.

`Brep.DraftFaces()` and `BrepOperations.DraftFaces()` rebuild a closed solid
from selected drafted supports. Convex planar cells keep the source plane
charts and trim their polygons to the new intersections. Coaxial conic and
cylindrical walls keep their periodic charts, share rebuilt circular rims
with the original cap planes, and verify clearance between inner and outer
walls at both caps.

Drafted circular walls expose their certified definition through
`BrepFace.DraftedSurface`. The face record carries the original chart and
draft inputs and uses the wall's own spline and conic label for readback
certification. Rigid motion and positive uniform scaling move both charts
with the definition. General affine transforms carry the geometry and
discard the draft definition, as does the native solid transform.

`Brep.GetOffsetExtensionReach()` estimates the support margin on one face
side from its radial neighbors. It samples the edge tangent planes and
combines the two signed displacements at a corner. Callers can keep selected
neighbor supports fixed. `ExtendForOffset()` starts with a ruled extension
at the requested distance and checks the width along the original side.
When matching spline rows give a positive lower bound and the strip is
too narrow, it tries one longer extension. A refused retry retains the
first extension and its side evidence.

`Brep.GetLocalOffsetReach()` takes replacement supports with face IDs and
bounds the new edge meetings and corner displacements from the original
boundary. It reports the reach, support shift, separated edges and transverse
edges. It supports planar meetings, coaxial circular cylinder rims, and
longitudinal sections of planar or parallel cylindrical walls. At a vertex
the calculation considers all incident faces. A closed-form circular section
can prove some transverse edges that the native interval search leaves
undecided. The query is also available through `BrepOperations`.

The optional `retainedSupports` provides alternate representations for
stationary faces. A bare B-spline can meet a plane in the old edge's normal
sections, or two planes at a corner. Interval bounds cover the full edge.
Beyond an open, clamped side, the calculation supports the ruled continuation
when the adjacent control rows have the same end-weight ratio throughout the
side. The represented meeting must have a certificate for the query to succeed.

`Brep.FindRoundBoundaryCrossings()` checks the supplied round faces and their
edge neighbors. Each planar witness identifies the two boundary edges and their
meeting point. A common topological endpoint within the edge tolerance is a
regular joint. The same query is available for portable bodies in `BrepOperations`.

### Topology history

`BrepHistory` stores exact face and edge origins in result record order.
An origin can identify an operand face or edge, a swept profile segment,
a cap, or an offset face. An intersection edge records the origins on
each side. Meeting sides are sorted and deduplicated so their identity
survives a change in operand order.

`SubstituteOperand` replaces an operand with the history that produced it.
`Compose` traces several intermediate bodies back to a shared operand list.
`RenumberOperands` joins aliases and can remove unreferenced operands.
Composition rejects a lineage it cannot express, such as an offset of a
merged intermediate face. The history snapshots remain available on failure.
`SolidCoreNativeBrepFile.ReadHistory` and `WithHistory` exchange these
records with the native metadata alongside the body's geometry.

`BrepOperations.ThickenSheetWithHistory` records the cap and wall roles
as the solid is built. A joined rail keeps each contributing edge, and a
wall receives an edge origin when its boundary carries one distinct
source edge. `BrepOperations.OffsetFacesWithHistory` records convex
planar face moves, planar strip and patch moves, moves on capped circular
cylinders and frusta, and moves of bounded circular, elliptical, or mixed
curved partitions on a planar face. Planar strip faces retain the source
patches that occupy area on the result support. Planar edges retain the
source spans on their translated support intersections. A rail at an
exterior step can continue an original side partition.
Conic rims and seams inherit the corresponding boundary edges of the input.
At a partition step, both rims inherit the original perimeter edge. The
wall and any connecting rails without continuing edges are generated.
Coplanar regions that move
together retain both face origins on the merged cap.
When a round follows a moved support, the rebuilt round, rails, and
seams carry their original identities. The face history marks the
explicitly selected face as modified even when a neighboring round
also changes shape or position.

`BrepOperations.ShellWithHistory` tracks retained and offset boundaries
for convex planar solids, whole spheres, spherical caps, capped circular
cylinders and frusta, and closed inward shells with separate planar or
conic branches. The face surrounding an opening inherits
the role of the outer cell. Each circular edge formed by intersecting a
cap and a flank inherits the rim of the cell that supplied that
intersection. For planar shells, splitting a boundary edge copies its
origin to each piece, and cleanup combines the origins of joined pieces.
A collapsed branch retains its exterior identities. A pinched branch
contributes the surviving inset flank, cap, and edges to its own cavity.
These operations return the new record and its history.

A thin rib can share a continuous planar wall with the stock below it.
When the opposing walls meet or cross during an inward shell, the shoulder cut
removes the consumed part from the cavity source. The shell retains the
complete outer rib, including its chamfer or exact cylindrical rounds.
The cut requires proof that the other retained boundaries lie below the
shoulder or are straight seams into the consumed rib. Every re-created
boundary of a persistent wall must lie within that wall's original trim.
Positive rational control hulls bound the trimmed curves of a planar face
and the modeled rectangle of a consumed curved face. Adjacent openings
share one imprint of the exterior and inner cavity.

If a straight polygonal extrusion retains its thin rib, the inset
cross-section comes from the intersections of consecutive displaced
supports. A single selected face stays on its original support. The
opening is the common part of the source face and that cavity face.

`TryGetVolumeEnclosure()` can certify mixed swept boundaries whose caps
and walls admit a common projection direction, including arbitrarily
rotated placements. It encloses the Green integral of each projected cap
using the actual rational trim lifts. In an inferred frame the stored
control net bounds the remaining flux of each face. The determinant of
the linear map converts the interval back to model-space volume.
For a positive-weight spline continuous across its active knots, the
calculation uses each intersecting Bézier patch. On an unclamped axis,
it extracts those patches over the active parameter interval. The
support and the UV trim can each reach degree 17, the pinned SolidCore
spline limit. When trims extend beyond the active domain, the outer
patches continue to the trim hull. The kernel subdivides a patch when
its control net does not yet prove a positive denominator. It accepts
the continuation when every required patch has that certificate.
A trim crossing an interior knot or a subdivision line is split into
intervals that fit one patch or a small interval where the possible
patch lifts are all enclosed.
The bounds include the flux of ruled strips between paired lifts and
the small caps that close remaining corner gaps. When two trims share an
edge interval, their knots give a common partition for the closing strips.
The calculation preserves the sign under reversal of the entire boundary.

For other supported rational faces, the kernel integrates directional
flux by sweeping each UV trim down through the intersecting V knot
spans. It bounds smooth sweep cells with the midpoint rule and interval
second derivatives. Above degree three, the bounds use homogeneous
surface partials through order three and differentiate the rational
projection within each patch. Cells that may cross a knot use a
pointwise range until subdivision isolates the crossing. It refines the widest cell
first and retains the intersection of the resulting volume bounds.
Soundness checks stop refining once the sign is proved, including the
allowance for closing strips and corner gaps.

Call `TryGetVolumeEnclosure(maximumWidth, out refinement)` to request a
width in cubic model units. A successful call supplies a certified interval
even when it cannot reach that width. Check `refinement.StopReason` for
`Reached`, `GapFloor`, `Budget`, or `Exhausted`. The adaptive path
subdivides both trim sweeps and paired boundary strips. The fixed corner
closures and the pointwise lower bounds on the strip allowances give a
`GapWidthLowerBound` for that certificate. At a `GapFloor` stop the
requested width is below this bound, and the returned width exceeds it
by at most the request. Splitting a strip keeps its original endpoints
for the corner allowance. `FixedGapWidth` is the outward contribution
from those fixed closure allowances.

`TryGetSurfaceAreaEnclosure` sums certified unsigned face areas in
square model units. It also accepts sheet bodies. Use
`TryGetFaceAreaEnclosure` for a selection or
`TryGetFaceAreaEnclosureRelative` to express the target as a fraction of
the current upper area bound. Repeated face identifiers contribute once
per occurrence. The area sweeps integrate the norm of the surface
normal, with inner loops subtracting holes. At a pole the calculation
uses the range of the integrand until it can bound smooth derivatives.
The result includes the best interval reached within the refinement
budget for the supported spline charts.

`TryGetVolumeMomentEnclosure` encloses the integral of a coordinate
monomial of total degree up to two over the oriented material region.
It reports the origin used for the coordinate offsets. The default
origin is the body box center, and an overload accepts a reference
point. Reversing the boundary reverses the moment's sign. The same
monomial primitive weights face flux, closing strips and end caps.

`TryGetMassPropertiesEnclosure` combines the verified area, positive
volume, and centered first and second moments at unit density. It
encloses the centroid in world coordinates and shifts the inertias and
signed products to the world origin. The result identifies the first
input enclosure that missed its width target.

`BrepOperations.OffsetSurfacesWithHistory` carries source indices from
each detached face through trim clipping and sewing. A zero-distance copy
retains its selected face identity. An offset cut can leave several faces
with the same offset source. A cap made at a vertex and an edge made by
opening a pole have no corresponding input face or edge. `StitchWithHistory`
retains an edge's source on each split piece and combines distinct sources
when two pieces are sewn together. A discarded sewing trial contributes
no lineage.

### Application provenance

`BrepProvenance` associates immutable application values with the faces,
edges, and vertices of one kernel snapshot. Implement `IBrepProvenance<T>` on an
immutable reference type and assign it a stable ID at or above 10000.
An ID is bound to one payload type within the process. Several payload
kinds can be used together. Attaching or replacing a value returns a new
snapshot and `Copy` carries the values by entity index.

`BrepStitcher.StitchWithProvenance` applies the split and merge rules in
the order of the accepted sewing edits. The original piece keeps its value
when splitting an edge. The removed edge supplies the merge rule and
receives the current value of the survivor as its argument. A rule that
returns null leaves the destination value in place. A discarded sewing
trial contributes no callbacks. Equal-gap ties follow the survivor chosen
by the managed stitcher.

`Brep.Imprint` inserts the tool's boundary intersections without removing
stock material. It handles transverse sections and coincident boundaries
with compatible face parameterizations. `BrepProvenance.Imprint` applies
split rules from the same edits. New section edges and vertices have no
application values. When multiple increasing cuts subdivide an edge, each
remaining interval carries its split value into the next cut. The managed
topology determines which fragment keeps the source ID.

`BrepProvenance.Boolean` carries values through supported material selection,
transverse and planar splits, and planar edge and vertex cleanup. A retained
matched planar edge or vertex receives the other operand's values for
application IDs missing on the primary entity. When a complete
opposed interface disappears and two collinear edges join across it, the
shorter edge supplies the merge rule. Equal spans use the edge of the
first operand for that rule. The joint vertex fills missing application
values from the other operand before merging into the far endpoint of the
deleted edge. Attributed planar faces whose native survivor order has yet
to be resolved are rejected before application rules are called.

The difference of two solids in a separating partial planar contact can
reuse the stock geometry while returning updated application values.
Removing the temporary section merges its split face back into the stock
face. When an edge split leaves equal halves, the appended half supplies
the merge value for the restored edge.

At matching circular caps, retained rim edges and vertices fill missing
application IDs from the other operand. Continuous walls merge their face
values into the primary wall and their seam values into the longer seam.
For equal seams the primary seam supplies the merge value. Face values
follow the identities of the contributing faces.

When the cap seams meet at different angles, a crease keeps both original
seam lines and carries each rim fragment's application values through the
split. A smooth join keeps the primary meridian. It adds a vertex at the
former seam on the far rim and preserves that vertex's original values.
The replacement seam segment starts without application values and takes
part in the normal seam merge. Continuation also applies the face split
and merge rules when repairing the periodic chart.

`CombineCoincident` explicitly transfers attributes from a second solid
after certifying one-to-one planar face and edge correspondence with the
same material sides. The first snapshot supplies the surviving topology.
These values are in-memory data on the provenance snapshot.

## Tessellation

Meshing samples B-rep geometry into triangles under geometric controls such as chord
deviation, angle, and edge length. A tessellator returns positions, indices, and
association with source topology as geometry data. Applications decide how to display
or otherwise consume those data.

## Error and tolerance contracts

Each operation defines the meaning of its tolerances. A length tolerance has units of
the model coordinates. Parameter, angle, and comparison tolerances express different
quantities. Ported operations document their supported inputs, the observables compared
with SolidCore, and any deliberate differences in failure behavior.

`Brep.AnalyzeHealing()` reports edge lengths, gaps at loop junctions, deviations from
face trims, and endpoint gaps with their witnesses. `Brep.NormalizeHealingTolerances()`
uses that snapshot to update the body, face, edge, and vertex tolerances in order.
The returned body preserves the input topology and the report retains the original
measurements. Each call selects a size class from the longest nondegenerate edge in
the input. The Record-based `BrepOperations` methods expose the same measurements and
updated tolerances. A face without an authored tolerance uses the body tolerance for
support validation. Its Record may omit the optional face tolerance field.

`Brep.FindHealingVertexCoincidences()` gives the initial ordered candidates and
the distance histogram of the voxel comparisons. `Brep.MergeHealingCoincidentVertices()`
edits that snapshot in candidate order. It keeps the first vertex's identity and
uses the position with more incident edges, breaking ties in favor of the first
vertex. A successful merge retires both original candidate records. A subsequent
scan can discover pairs that still need merging. `Brep.RepairDegenerateEdges()`
squeezes open degenerate edges onto their start vertices and deletes supported
closed edges in reverse candidate order. These edits leave neighboring geometry
in place. The reports identify the original entities and the first refused edit,
if any. The matching `BrepOperations` methods also publish portable snapshots.

`Brep.RepairDegenerateFaces()` classifies faces from their boundary geometry and
the stored edge tolerances. It squeezes the selected faces and discards the wire
edges and isolated vertices released from their boundaries. A surviving face or
wire keeps its incident vertices. The Record-based repair entry can also load an
outer point-loop face for healing. The regular Record validator continues to
require a trimmed outer loop when a face has loops.

`Brep.TryRepairExteriorRegion()` rechecks a two-region body's exterior by ray
casting and labels the other region as material. If import metadata says that a
multi-region body's exterior was marked solid, pass `exteriorMarkedSolid` to run
the same exterior search for that body. A changed exterior starts the circular
region order, and shell ownership is reindexed to match. `Brep.TryClassifyNestedRegions()`
walks opposite shell sides from the exterior and alternates material and void. It
places each reached region's enclosing shell first. Both operations are also
available on portable bodies through `BrepOperations`.

`Brep.RepairClosedSheetRegions()` finds faces whose two sides belong to the same
shell and reach distinct closed components through radial edges. It attempts each
affected pair once and reports the new shell and region. Separate closed components
inside the same input shell can share the repaired pair of shell owners and still
produce disconnected-shell findings. Open sheets and faces with separate shell
owners keep their current assignment. The portable operation reports shell IDs in
the order reconstructed from each Record.

`Brep.SplitDisconnectedShells()` separates the face-shell components that remain
after a region repair or removal of a shared boundary. Connectivity uses vertex
identity and attached wires. The first component keeps its shell ID, and exterior
components keep their owner. A split bounded region keeps each cavity with its
direct container and copies its material flag to any additional regions. Use the
same operation on portable bodies through `BrepOperations`.

`Brep.RemoveTouchingSolidSlitLoops()` detaches an inner loop when every edge
occurs twice in that loop and belongs to another face. It retains the shared
spatial edges and splits any disconnected shells after the edit. The same
operation is available on portable bodies through `BrepOperations`. Boolean
assembly removes these contact retraces before checking closure. When a
contact follows an existing seam with its own parameterization, the retained
face keeps the seam and its parameter-space trims. A subtraction that keeps
the entire first material boundary returns the first operand for line contact.

`Brep.RelocateProblemFaceSeams()` records the initial crossed, missing, and near-miss
seam findings and attempts each queued face once. A crossed or missing seam qualifies
the face for editing. A near-miss finding alone is recorded without moving the seam.
On a supported periodic spline surface, the operation places the natural seam in a
free parameter interval and keeps the trims on their original spatial edges. The
report includes the findings before and after each attempt and the axes that moved.
The edit preserves topology and is available on portable bodies through
`BrepOperations`.

`Brep.RepairCrossedBoundaryPoles()` subdivides edges at unmarked natural poles. It
reports the split stations, new vertices, and child edges. `Brep.RepairCrossedBoundarySeams()`
subdivides edges at U and V seams in that order and records the remaining seam
findings. Both operations update the incident trims with each split. The seam pass
can add a point loop at an interior corner shared by two periodic axes.

`Brep.RepairMissingFaceSeams()` revisits faces with missing seams in reverse input
order. It adds shared seam edges and retains the input face ID for one patch. The
report lists any additional patches and the seam directions considered for each
face. A complete partition is published when the resulting patches resolve those
seams. A point loop on an inserted seam becomes a vertex of the shared boundary.
All three operations are available for portable bodies through `BrepOperations`.
