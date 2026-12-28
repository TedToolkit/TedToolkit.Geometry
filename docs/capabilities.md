# Geometry capabilities

For a first example, see the [project README](../README.md#quick-start).
For STEP, meshes, or Sketch, start with the [documentation guide](README.md).

- [Solids and topology](#solids-and-topology)
- [Solid queries and measurements](#solid-queries-and-measurements)
- [Curves and curve editing](#curves-and-curve-editing)
- [Surfaces and surface editing](#surfaces-and-surface-editing)
- [Intersections and spatial queries](#intersections-and-spatial-queries)
- [Geometry and numerical foundations](#geometry-and-numerical-foundations)
- [Evaluate a curve](#evaluate-a-curve)

## Scope and verification

The kernel uses double-precision geometry for CAD and modeling applications.

The [pinned SolidCore revision](../solidcore-pin.json) is the sole target for feature
parity, the source for algorithms, and the native conformance reference. The scope
covers curve and surface algorithms, B-rep topology, solid modeling, geometric
queries, and tessellation. Tessellation returns mesh data that host applications
can consume. TUnit ports applicable Rust regressions and checks native results
alongside independent geometric invariants.

The [five C# modules](architecture/geometry-kernel.md) separate kernel
computations, portable records, conversion, operations, and tessellation. The
first [hollow-cylinder regression](porting/hollow-cylinder.md) exercises
all five modules against SolidCore and closed-form geometric invariants.

Host applications own visualization and interaction, including viewports, rendering,
camera controls, and interactive CAD tools.

The current preview evaluates non-periodic 3D B-spline and NURBS curves and
tensor-product surfaces with clamped or unclamped ends. See
[the porting inventory and batch plan](porting/README.md) and
[the geometry model](geometry-model.md).

## Solids and topology

[Planar B-rep primitives](porting/planar-brep.md) construct exact rectangular
and circular sheets with oriented topology and parameter-space trims.

[Solid boxes](porting/solid-boxes.md) construct closed rectangular solids,
annular sectors, and full hollow cylinders with shared B-rep edges.

`BrepOperations.SweptVolume` returns the volume occupied by a solid as
it translates along a segment. It accepts a single outward convex polyhedron
with planar polygon faces and at most 4096 straight edges. The result
keeps the walls swept by the silhouette edges, even where a wall shares
a plane with an original face. For example, translating a 10 × 6 × 4 box
by (8, 5, 0) produces a solid of volume 632 with 12 faces.
The [slide tests](../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumeParityTests.cs)
include the near-tangent cases where a face's motion cannot be resolved.
For a long slide or a tight model tolerance, the operation can require
an exactly representable translation of the line segments and planes.
Convexity is checked at the size of the source solid. The
[plate examples](../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumePlateTests.cs)
use the returned body as the second operand of
`BrepOperations.Boolean` with `BrepBooleanOperation.Difference`.
A full circular cylinder can also travel perpendicular to its axis.
Its swept section has two semicircles joined by straight lines. See the
[drum and end-mill cuts](../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptCylinderSlideTests.cs).
An oblique cylinder slide is unsupported.

`BrepOperations.SweptVolumeAlong` accepts a sequence of
`SweptVolumeMove.Line` and `SweptVolumeMove.Arc` moves. The
[rounded-corner cut](../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumePathTests.cs)
uses a cylindrical tool with a fixed axis. Each line translates the tool
across its axis. Each arc carries it around a parallel axis without
changing the tool's orientation. The swept solid can be used directly
as a Boolean cutter.

For a [blind hole breaking out through a cubic extrusion](../tests/TedToolkit.Geometry.Tests/OpsTests/PeriodicBoreShellTests.cs),
`BrepOperations.Shell` can build a closed cavity with a negative wall
distance and no open faces. The hole and the extrusion must share the
Z direction. The operation keeps the original outer spline even when
the expanding bore crosses its seam. The
[four-face loft](../tests/TedToolkit.Geometry.Tests/OpsTests/LoftRingThickenTests.cs)
supports one-sided thickening from the circular end to the rectangular rim.

`BrepOperations.OffsetFaces` can displace both lands and the flanks of an
[existing right-handed thread](../tests/TedToolkit.Geometry.Tests/OpsTests/ThreadLandOffsetTests.cs).
Include the terminal round when present. Selecting the cap moves it with
the thread. Leaving it out keeps the cap on its original plane.

`BrepOperations.TryChamferSplineNotchRimFacing` picks the first support
by the facing direction. For the [rounded notch](../tests/TedToolkit.Geometry.Tests/OpsTests/RoundedNotchChamferTests.cs)
select the back edge and the three connected edges on each side.
The first setback follows the top, round and upright wall in turn.
Use `TryChamferSplineNotchRim` to name the first support of each edge
explicitly. The tested seven-edge path crosses a constant-radius round
between a vertical spline extrusion and its horizontal cap.

`BrepOperations.OffsetFacesWithHistory` can move a cylindrical wall
inward past [two small rim notches](../tests/TedToolkit.Geometry.Tests/OpsTests/NotchWallOffsetTests.cs)
where a circular plug meets a socket. The move must close both
notches. The plug remains, with two new intersection edges.

[Uniform rounded boxes](porting/rounded-boxes.md) combine planar sides,
cylindrical edge rounds, and spherical vertices in one closed solid.

[Selected box rounds](porting/selected-box-rounds.md) round selected
edges of an existing rectangular solid with planar clips, elliptic mitres,
and spherical corners. Disconnected groups can use different radii.

For a rectangular blind pocket, select the four floor edges and three
upright edges in one `BrepOperations.TryRoundSelectedEdges` call.
Assign the same radius to all seven. The unselected corner keeps a
vertical edge from the shoulder to the opening. The two floor rounds
below it meet along an ellipse. The other three corners have spherical
patches. The depth must exceed the radius and each clear floor span must
exceed its diameter. [Tray regression](../tests/TedToolkit.Geometry.Tests/TrayFilletVolumeParityTests.cs)

For a symmetric extruded [U-channel](../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/ChannelRimRoundTests.cs),
`TryRoundSelectedEdgesWithRefusal` accepts one common radius on the
five inner rim edges. The line and arc guides can depart from tangency
by up to 0.25° if the wall leaves room for the round.

[Linear-radius rounds](porting/linear-radius-rounds.md) construct the
exact rolling-ball envelope between planes and clip one edge of a rectangular
solid. A taper to radius zero closes at the original vertex.

[Linear-radius perimeter junctions](porting/variable-edge-junctions.md)
connect adjacent rounds at their law-radius rail stations around a convex
polygonal cap, including solids with inclined side faces.
They also join a straight-edge linear-radius round to a box's existing
quarter-cylinder round.

[Spline radius laws](porting/cubic-radius-rounds.md) fit the straight-edge
ball envelope across nonuniform B-spline spans and clip it to the end planes
of a rectangular solid. Polynomial and rational laws preserve exact planar
contact rails. Polynomial and rational tapers can close at one or both original
vertices of a planar solid.

[Radius law corners](porting/radius-law-corners.md) build spherical dip
zones and shared peak intersections where adjoining spline pieces have
different slopes. A rounded box edge can also taper to zero on either side of
an interior peak.

[Exact round removal](porting/fillet-removal.md) restores the shared sharp
edge of a four-sided fillet with planar neighbors or a ring fillet on
coaxial analytic supports or a plane and a spline extrusion.

[Mixed corners](porting/rolling-ball-spines.md#mixed-chamfer-insertion-into-a-closed-solid)
join a convex straight chamfer to a concave circular chamfer and trim both to
planar caps in the input solid.

[Bounded surface intersections](porting/surface-sections.md) clip
sphere-plane, sphere-sphere, sphere-cylinder, sphere-cone, sphere-torus,
cylinder-plane, cone-plane, torus-plane, spline-plane, and plane-plane
sections to both charts. They also cover bounded cylinder pairs,
cylinder-cone pairs, cone pairs, torus-cylinder and torus-cone
sections, torus pairs in general placements, and bounded spline pairs.
The results include corresponding parameters and lift error information.
`SurfaceIntersections.IntersectSplines` can return just the two end
rims of matching closed polygonal tubes. This requires the same complete
bilinear chart, a common translation, constant weights along each ruling,
and a strictly convex projection along the rulings. The spatial endpoints
of each rim coincide. The UV curves preserve both sides of the seam.
The direct check covers up to 512 sides and falls back to the general
solver if it cannot establish closure or resolve the UV lifts.
Extrusion-plane sections preserve exact cap splines and clip their
coincident regions to the plane window. A folded coincident band returns
its outer boundary when the sweep covers the clipped window across the band.
`Brep.Boolean` and `BrepOperations.Boolean` compute union, intersection, and
difference for closed manifold solids with separate or transverse boundaries.
They return closed B-reps with material and cavity regions. Empty results have
an exterior region and can pass through Record and Convert. See the
[verified Boolean cases](porting/solidcore.md).
A controlled sweep can cut a symmetric [flute touching a cylinder](https://github.com/TedToolkit/TedToolkit.Geometry/blob/9e5b083fb6316b028cd4d999058aba15397edcc4/docs/porting/solidcore-374713f.md#axial-twists-against-a-cylinder).
Pass the cylinder first and the swept tool second with
`BrepBooleanOperation.Difference`. The tool must span both end planes
and its outer arc must follow the cylinder through the twist.

[Conic solids](porting/conic-solids.md) construct capped cylinders, cones,
and frustums, including exact UV boundaries at cone apexes.

[Toroidal bodies](porting/torus.md) provide exact doubly periodic surfaces
and B-rep topology for ring, horn, and spindle tori.

[Spherical solids](porting/sphere-solids.md) construct the one-face sphere
with singular pole trims and the four-face sphere with nonsingular charts.

[Spherical ball corners](porting/ball-corners.md) construct an exact
open shell from contact directions or solve it from planar and supported
mixed plane–quadric configurations.

[Angular primitives](porting/angular-primitives.md) construct capped
spherical, conic, cylindrical, and toroidal sectors, plus cones with tilted
elliptic ends.

[Profile sweeps](porting/profile-sweeps.md) translate and revolve supplied
spline profiles, with repeated bands, end caps, and shared B-rep topology.

[Boundary blends](porting/surface-guided-loft.md#blends-between-face-boundaries)
construct ruled or derivative-controlled transitions between selected face edges.

[Draft sweeps](porting/draft-sweep.md) build ruled walls between a spline
profile and its offset, with mitered or rounded corners and selectable end caps.

[Planar path sweeps](porting/planar-path-sweep.md) carry a profile along a
planar path with sharp straight-span joints, optional caps, and nested regions
on closed paths.

[Pipe sweeps](porting/pipe-sweep.md) carry a circular section along a spline
centerline with rotating or fixed section orientation and optional end disks.

[Curve sweeps](porting/curve-sweep.md) carry arbitrary spline profiles or
selected B-rep boundaries with placement, scaling, and cap options.

[Non-manifold linear sweeps](porting/non-manifold-linear-sweep.md) translate
selected faces, edges, or vertices of a B-rep, with shared interfaces, sheets,
and wire edges.

[Non-manifold rotational sweeps](porting/non-manifold-rotational-sweep.md)
revolve B-rep selections, including axis contacts, circular wires, and full turns.

[B-rep boundary stitching](porting/brep-boundary-stitching.md) joins
sheet boundaries into oriented shells and closed material regions.

[Whole-body stitching and orientation](porting/brep-whole-body-stitching.md)
repairs eligible boundaries in two tolerance passes and orients surface charts.
The orientation query can also work directly on unsewn trimmed faces.

[Selected-face stitching](porting/brep-selected-face-stitching.md) imprints
planar face intersections, merges coplanar overlap cells, and joins eligible rims.

[Advanced B-rep stitching](porting/advanced-brep-stitching.md) exposes
short-edge cleanup, vertex splitting, manifold restrictions, and sliver removal.

[B-rep face-pair stitching](porting/brep-face-pair-stitching.md) checks
selected boundaries, joins eligible lamina vertices, and can remove matched faces.

[B-rep normal orientation](porting/brep-normal-orientation.md) propagates
the orientation of a seed face along sewn edges and nearby unsewn boundaries.

### Close a UV trim joint

Call `body.TryFixUvTrimCurves(current, out var edited)` with the outgoing
edge use in the natural loop order. This reseats both ends at the projected
vertex. On refusal the output is the original snapshot. A closed joint or
a gap larger than one twentieth of the shorter chart dimension is refused.

The default checks the whole curve when an allowance needs to grow. Pass
`certifyGeometry: false` to allow the sampled rule for this edit. If the
previous samples fall outside the current allowance, or the proposed
allowance reaches 1,000 times model tolerance, the method falls back to
the whole-curve check. Inspect the returned body's edge and vertex
tolerances before using them in a downstream operation.

## Solid queries and measurements

[B-rep ray firing](porting/brep-ray.md) returns the first face, edge, or
vertex hit and classifies the region on the origin side of that contact.

[B-rep ray and point intersections](porting/brep-ray-intersection.md)
return incident face UV coordinates, world positions, and outward normals.

`PlaneDistanceQueries.TryGetGap` measures triangle/segment/point samples
against an infinite plane, and `TryGetFarthest` measures point samples.
Both return the perpendicular distance and the witnesses on the plane and
shape. For portable B-reps, `PlaneDistanceOperations.TryGetGap` and
`TryGetFarthest` use tight directional levels and closest-surface queries
on the selected material region. Separate pieces on opposite sides retain
their own distances. The query returns `false` when the bounded search
cannot resolve an actual surface witness.

`Brep.GetPlanarEdgesTolerance` and its `BrepOperations` record facade compute
the body-scale tolerance for downstream planar-edge readback. The scale
includes vertices and intrinsic quarter, midpoint and three-quarter edge
stations. `Brep.GetCylinderAngleInV` identifies the chart's angular direction,
and `GetCylinderAxialExtent` measures the actual trimmed boundary along the
cylinder's physical axis. Check `WithinTolerance` before relying on the
extent when a curve search consumes its work budget. See the
[current migration evidence](porting/solidcore-0c742e1.md#wave-1f--cubic-profile-restriction-planar-edge-tolerance-and-bore-extent)
for the supported inputs and outstanding Boolean integration case.

`PlanarProfileOperations.CubicContains` tests whether a portable cubic Bézier
segment is a restriction of another. Either traversal direction is accepted;
the comparison proves all four restricted controls within the coordinate
rounding tolerance after proposing endpoint parameters.

`Brep.GetFaceBoundaryEnds` returns actual points at the directional extrema
of selected face boundaries, including inner loops and shared edges. The query
handles trimmed conics, exact spline images, regular surface traces and selected
spline projections and offsets. The query refuses an offset if the trim contains
an unresolved pole or singular direction. Use
`Brep.GetFaceMinimumRadius` to search a trimmed face for its largest absolute
principal curvature and the corresponding position. The radius query uses
the retained exact definition of a procedural blend. Both queries have a
`BrepOperations` record facade. The radius search is sampled, with a local
compass refinement, and does not certify a global minimum.

`MeshSimplification.CreateLevels` reports a running sampled deviation over
source and simplified mesh vertices and triangle centroids in both directions.
This includes coverage lost from the original surface and stops at an empty
or unmeasurable level. The collapse preserves its documented topology guards.

`Brep.GetRayBounds` and `BrepOperations.GetRayBounds` report the
conservative body extent for ray selection, including interior control-net
bulges on linear-axis spline faces and authored entity tolerances.
`PlanarSurface3d.TrimCurveToDomain` returns source-parameter ranges inside
the requested and owned plane rectangle. `PlanarSurface3d.MatchesOrientedFace`
checks ordered orientation and plane height, while
`Transform3d.TryCreateZFrame` builds a proper placement frame.
`BrepMesh.IsPlacedCopy` compares the indexed geometry and transformed normals
of a mesh under a given placement.

`CurveLength.GetLengthAndMidpoint` and `CurveOperations.GetLengthAndMidpoint`
return a curve's measured arc length and its halfway position over a bounded
parameter interval. `DrawingLineGeometry`, `DrawingLoopGeometry` and
`DrawingCentreLineGeometry` expose reusable planar view clipping, straight-run
and circle recognition, alignment and dimension stroke geometry.

To draw selected instances in an assembly, pass one flag per placement in
`OrthographicSceneOptions.DrawLines` to `OrthographicScene.Project`. For example,
`DrawLines = [true, false]` draws the first instance and lets the second hide
parts of it. An empty selection array draws every placement. Use the placement
index when reading the result because a suppressed track can have empty pieces.

`DrawingSectionView.Create` accepts a straight full cut or a two-leg
half cut. Pass the parent view frame, the cutting points in that view
and the side to keep. Use `GetKeptLoop` for the closed cutting profile.
For hatching, pass the projected material faces, with their holes, in
paper millimetres to `Hatch`. Read `Filled` first. A group of narrow faces
can request a solid fill and produce an empty stroke array.

To test an angle across a shortened view, call
`DrawingBreakMap.KeepsDirection` on each model edge. Use
`KeepsPlacedDirection` for endpoints already placed on the unbroken sheet.
`TryMapToPaper` returns false inside a deleted span and `TryMapToModel`
returns false inside the gap. Measure the angle on the original edges.

`DrawingDashPath.TryAdvance` writes the starting phase to `phase`.
Supply the segment lengths in traversal order and reset the run when the
source or visibility changes. `DrawingRadiusDimension.TryGetTubeCentres`
finds both tube centres when the view normal is perpendicular to the torus axis.

`AnnotationTextFrame.Turned` takes degrees in a Y-down drawing plane.
Include the frame corners before querying `Anchor`. For a table, pass
one rectangle per cell to `AnnotationLayout.TableLines`. Count a merged cell once.
`AnnotationLayout.DimensionLines` returns ordered extension lines and arrows.

`BrepHistory.SubstituteOperands` composes every operand's originating lineage
in canonical record order.

`BrepRayScene<TOwner>.TryPrepare` takes a portable body, one nullable owner
per face and optional opaque context bodies. Call `TryFront` with a raw ray
parameter interval and a work counter. For example, a direction of (−2, 0, 0)
travels 10 model units at t=5. A successful query can still return
`Unresolved` if another face could hide the first hit. An exhausted counter
returns `false` with `ProofWorkExhausted`. Retry with a fresh budget.
On short budgets, [equal-depth face order](../tests/TedToolkit.Geometry.Tests/TessTests/TessRayOrderingTests.cs)
can affect how much work remains. Scenes with up to 32 candidates
preserve input order for ties, as do longer runs already in depth order.
The [scene tests](../tests/TedToolkit.Geometry.Tests/TessTests/TessRaySceneTests.cs)
cover planes and clamped polynomial and rational spline patches. The
scene isolates Bézier spans of the surface and its UV trims. For example,
a ray inside the bounding square of a [circular cap](../tests/TedToolkit.Geometry.Tests/TessTests/TessRayCurvedTrimTests.cs)
can miss the disk. A ray on its rim can remain unresolved.
For imported rational faces, keep the original homogeneous controls
in the portable record. A kernel round trip retains them on unchanged
splines when their projections match the stored surface.

`BrepConverter.FromSolidCoreRecord` accepts a native `Nurbs.plane`
placement on an exact round's plane support when the spline is a single
clamped span in each direction with equal weights. The frame and signed
UV scales must reproduce the spline's affine parameter map. The portable
record keeps the spline for contact evaluation. It omits the redundant
placement. See the [plane support import tests](../tests/TedToolkit.Geometry.Tests/BrepConverterTests/NativePlaneSupportImportTests.cs).

`SurfaceGridSubdivision.Divide` reuses sampled points along a split line
and at shared anchors within one call. Check `ReachedLimit` before relying
on the requested refinement. The line cap includes both endpoints.
With `UseStructuredFaceGrids`, the tessellator can refine an aligned
boundary directly and share the other direction's subdivision across
layouts. A sufficiently dense grid still needs both directions to
determine whether to thin it.
A [structured face](../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceGridLimitParityTests.cs)
counts intervals, so an 8,192-interval division can have 8,193 lines.
Inspect `FaceRefinementLimits` for residual error when the point
budget runs out.

`SheetDevelopmentOperations.Develop` returns bend zones and trims separately.
Set `StartRelief` or `EndRelief` on a bend to
`new SheetBendReliefRecord.Obround(2, 1)` for a two-unit slot with a
one-unit relief depth. The cut follows a semicircle at the panel end when
there is room for a straight side. A shorter slot stays rectangular.
Use the trim region for the cut profile. The tangent segment still joins
the original two corners of the rectangular slot.
Use `new SheetBendReliefRecord.Outline()` to carry adjacent straight or curved
[panel or hole edges](../tests/TedToolkit.Geometry.Tests/OpsTests/SheetOutlineEndTests.cs)
across a free bend end. A return toward the tangent and a fit that
exceeds tolerance give distinct `SheetOutlineEndException` reasons.
Arcs, Bézier curves and rational conics use cubic Hermite spans on the neutral bend.

[B-rep closest points](porting/brep-closest-point.md) project to
vertices, edges, and trimmed faces and retain tied topology witnesses.
`BrepOperations.Meets` and `MeetsEach` test material contact and boundary
proximity on portable records. `GetBoundaryDistance` returns a certified
distance bracket with both witness points.
`BrepOperations.Gather` keeps the input topology separate. When all body
tolerances are positive it takes the smallest one, preserving each face,
edge and vertex tolerance. `Stitch` and `Sew` join matching boundaries and
report whether they enclose a manifold solid. After sewing, if the largest
entity tolerance reaches 1,000 times the body tolerance, the body and any
smaller entity tolerances rise to 1.01 times that largest value divided
by 1,000. `GetOpenEdges` returns the edge IDs with one face occurrence
in record order.
When a shorter sheet side joins part of a longer one, the remaining
[open segments](../tests/TedToolkit.Geometry.Tests/OpsTests/SplitStitchTests.cs)
retain their intervals on the original line. The joint tolerance
covers the gap on the matched portion.
`BrepOperations.MergeFaces` removes redundant face boundaries on supported
charts, with an option to retain selected input edges.

[B-rep point classification](porting/brep-point-classification.md)
resolves a boundary witness, material region, cavity, or exterior.

[Trimmed-face point queries](porting/face-point-queries.md) classify UV
coordinates, find an interior sample, and project to a single face and its boundary.

[Single-edge queries](porting/edge-point-queries.md) expose the original
trimmed parameter interval, classify parameters, project points, and evaluate unit tangents.

[Edge bounds and length](porting/brep-edge-metrics.md) compute model-space
boxes and measure arc length along the edge's trimmed interval.

[Face and body bounds](porting/brep-bounds.md) enclose trimmed faces,
standalone wires and vertices, and complete B-rep snapshots.

[B-rep material census](porting/brep-material-census.md) counts distinct
material regions and enclosed voids, including solids nested inside cavities.

[B-rep copying](porting/brep-copy.md) creates an independent topology
snapshot with the same geometry, entity IDs, and attributes.

[B-rep transformations](porting/brep-transforms.md) place, rotate,
translate, and scale geometry while retaining topology IDs and UV trims.

[Trimmed-face area and centroid](porting/brep-face-measures.md)
integrate the area and spatial first moments inside a face's trim loops.

[Body surface area and volume](porting/brep-body-measures.md) measure
faces and enclosed material, including bodies with shared interfaces and voids.

[Mass properties](porting/brep-mass-properties.md) compute the uniform-density
mass, centroid, inertia moments, and inertia products of a manifold solid.

[Entity mass attributes](porting/brep-mass-attributes.md) add effective volume
for sheets with thickness, wire edges with cross-sections, and isolated vertices.

## Curves and curve editing

[Circles and circular arcs](porting/circle-arc.md) support three-point and
tangent-based construction, rational quadratic controls, and nearest and
farthest point queries.

[Circular B-splines](porting/curve-circular-factory.md) represent full circles
and directed arcs as clamped rational curves of degree two, four, or five.

[Line and plane intersections](porting/radial-intersections.md) cover
lines with spheres and projected conics, and planes with circles.

[Circle-pair intersections](porting/circle-pairs.md) cover projected
coplanar circles and circular sections on the same sphere.

[Circle analysis and fitting](porting/circle-analysis.md) provides
geometric silhouette points, sampled circle gap estimates, and tangent arc
fitting.

[Curve differential geometry](porting/curve-differential.md) computes
signed curvature, Frenet frames, and parametric and geometric continuity
from supplied derivatives.

[Surface and volume directional derivatives](porting/directional-derivatives.md)
evaluate the chain rule through third order and surface Hessians in two
parameter directions.

[Geometric predicates](porting/geometric-predicates.md) classify local
curve contact, four-point bends, and perpendicular separation of direction cones.

[Spline knot utilities](porting/spline-knots.md) distribute new knots
inside a parameter interval and compute Greville abscissae for curves and surfaces.

[Curve knot insertion](porting/curve-refinement.md) refines polynomial and
rational B-splines while preserving the curve at the same parameters.

[Knot spacing refinement](porting/curve-knot-spacing.md) bounds the ratio
of neighboring active span widths by inserting midpoints.

[Curve knot removal](porting/curve-knot-removal.md) removes copies of a
chosen knot within a local deviation tolerance.

[Multi-knot simplification](porting/curve-knot-simplification.md) removes
interior knots within a total deviation tolerance and can preserve endpoint derivatives.

[Refitting after knot removal](porting/curve-refitting.md) improves the
fit to source samples while retaining the reduced spline's endpoint constraints.

[Point-set refitting](porting/curve-point-refit.md) moves spline controls
toward a set of target points, supports fixed positions and endpoint constraints,
and returns the closest distance for each target.

[Local point interpolation](porting/curve-force-point.md) moves the
supported controls to pass through one point at a fixed or projected parameter.

[Curve endpoint deformation](porting/curve-endpoint-deformation.md)
moves either end of a bounded curve and preserves or directs its tangent.

[Ordered point approximation](porting/curve-point-approximation.md)
constructs a polynomial spline with endpoint or seam constraints and an optional
maximum point distance.

[Curve reversal](porting/curve-reverse.md) reverses the control net and
parameterization and maps the active domain.

[Curve splitting](porting/curve-split.md) creates two pieces in the
original parameterization and supports full-multiplicity breaks.

[Curve extension and arc length](porting/curve-extension.md) continue an
endpoint span by parameter or distance and measure length over spline intervals.

[Tangent and reflected extension](porting/curve-geometric-extension.md)
add G1 and G2 join constructions to the same extension APIs.

[Curve extraction and parameter mapping](porting/curve-parameterization.md)
select a subcurve and move its active domain while preserving its shape.

[Curve degree elevation](porting/curve-elevation.md) raises the degree
while preserving the parameterized curve and its interior continuity.

[Curve degree reduction](porting/curve-degree-reduction.md) lowers the
degree by one or as far as a supplied model-space tolerance permits.

[Curve compatibility](porting/curve-compatibility.md) gives a set of
B-spline curves a common degree, domain, knot vector, and rational form.

[Cubic construction and open interpolation](porting/curve-interpolation.md)
create curves from control polygons or fit curves through sample points,
with optional endpoint derivatives.

[Hermite interpolation](porting/curve-hermite.md) fits a quadratic or
cubic spline to positions and first derivatives or tangent directions at
every sample, with explicit knot and rational weight options.

[Local C¹ cubic interpolation](porting/curve-c1-interpolation.md)
estimates Akima tangents from ordered points and interpolates them with a
polynomial cubic B-spline.

[Circular arc interpolation](porting/curve-arc-interpolation.md)
passes through ordered points with tangent-continuous circular arcs and
straight spans in a quadratic NURBS.

[Endpoint interpolation](porting/curve-endpoint-interpolation.md)
constrains either end of an open spline and selects usable interior knots
from a suggested basis.

[Closed interpolation and higher curve derivatives](porting/curve-closed-interpolation.md)
match the specified derivative orders across a closed seam and evaluate
one-sided derivatives of polynomial and rational splines.

[Homogeneous curve control nets](porting/curve-homogeneous.md) support
zero and signed weights, one-sided derivatives, and explicit projection failure.

[Spline projection onto a plane](porting/curve-plane-projection.md)
supports normal, oblique, and perspective projections with the original
degree and parameterization.

[Spatial curve approximation](porting/curve-approximation.md) fits
piecewise cubic splines at requested parameters and reports sampled deviation.

[Polynomial approximation of rational curves](porting/curve-polynomial-approximation.md)
fits a cubic on the original domain with a whole-curve positional error bound.

[Cubic Hermite curves](porting/hermite-curve.md) provide exact endpoint
derivatives, Bézier conversion, coordinate bounds, and planar offset fitting.

[Composite curves](porting/composite-curve.md) retain ordered segments,
traversal directions, parameter intervals, and one-sided joint evaluations.

[Composite approximation and enclosures](porting/composite-segments.md)
fit oriented segments and bound selected portions of a chain.

[Composite assembly](porting/composite-assembly.md) orders unordered
splines into open chains and closed loops with optional straight gap bridges.

[Directional curve offsets](porting/offset-curve.md) evaluate signed
offsets, one-sided derivatives, and reversed or clipped traversals.

[Simple spline offsets](porting/simple-offset.md) infer or accept a
reference normal and fit the full signed offset in the original domain.

[Composite offsets](porting/composite-offsets.md) retain source
parameters and add linear extensions, fillets, or chamfers. Trimmed
offsets split intersections and open-end folds, then retain the pieces
outside the forbidden zone with their original geometry and provenance.

[Single-spline offsets](porting/composite-offsets.md#single-spline-offsets)
can close the ends of an open two-sided offset with exact semicircles.

[Homogeneous curve editing](porting/curve-homogeneous-editing.md) refines,
splits, and reverses raw weighted controls, including those at projection poles.

[Homogeneous extraction and elevation](porting/curve-homogeneous-ranges.md)
clamps subintervals and raises the spline degree in weighted coordinates.

[Homogeneous knot removal and degree reduction](porting/curve-homogeneous-reduction.md)
simplify signed and zero-weight control nets within a model-space deviation budget.

[Homogeneous multi-knot simplification](porting/curve-homogeneous-simplification.md)
removes eligible knot copies while preserving selected endpoint derivatives.

[Homogeneous arc length](porting/curve-homogeneous-length.md) measures full
or partial spans with signed weights and reports undefined projection intervals.

[Sampled curve length](porting/curve-sampled-length.md) sums chords on a
uniform parameter grid for spatial curves.

[Distance-based knot insertion](porting/curve-distance-insertion.md)
refines Cartesian and homogeneous curves using per-span chord estimates.

[Signed arc-length travel](porting/curve-arc-travel.md) finds the parameter
reached from an arbitrary start and reports travel past the active domain.

[Arc-length reparameterization](porting/curve-arc-parameterization.md)
maps each spline section to its measured length while preserving its control net.

[Chord-length sampling](porting/curve-chord-sampling.md) returns ordered
point and parameter pairs with their measured spacing error.

[Arc-length rebuilding](porting/curve-arc-length-rebuild.md) uses those
samples to fit a cubic spline with endpoint derivative constraints and an
optional sampled deviation measurement.

[Curve continuity evaluation](porting/curve-continuity.md) compares
the two sides of knots, joins, and closed seams across spline and analytic curves.

[Checked line and ellipse factories](porting/line-ellipse-factories.md)
construct unbounded lines, line segments, and full ellipses. Segments and
ellipses can also produce B-spline control nets.

[Planar outlines](porting/planar-outlines.md) construct rectangles and
regular polygons as ordered, closed sequences of line segments.

[Elliptical arcs](porting/elliptical-arcs.md) cover parameter angles
and polar rays, with signed sweeps and rational spline conversion.

[Helix fitting](porting/helix-fit.md) constructs cubic approximations
of cylindrical and conical helices with validated input and fit tolerance.

[Curve loop ordering](porting/curve-loops.md) groups spline curves into
closed traversals and returns their orientations, common plane, and bounds.

[Curve tessellation](porting/curve-tessellation.md) produces parameterized
polylines using chord height, tangent angle, and segment length criteria.

[Planar region grouping](porting/planar-regions.md) classifies closed
curve loops as outer boundaries, holes, and islands and orients their traversals.

[Line and arc fitting](porting/line-arc-fit.md) approximates a spline with
oriented line segments and circular arcs and records the associated source intervals.

[Parabolas and hyperbolas](porting/open-conics.md) provide STEP
parameter evaluation, inversion, reversal, and exact quadratic spline conversion.

## Surfaces and surface editing

### Rebuild a patch within a tolerance

Use `BSplineSurface.RefitUniform` to keep the original parameter rectangle.
For a clamped polynomial patch, `RebuildUniform` returns a unit-square
surface with a certified upper bound on the distance at corresponding
normalized parameters. Both operations preserve the four corners. A
degree-one fit with one span in each direction fits just those corners.

For a single editable face, `Brep.RebuildSplineSheet` also checks the bound
against your limit in model units. The bound is available when the fit
exceeds the requested tolerance.

```csharp
var (sheet, bound) = body.RebuildSplineSheet(
    degreeU: 3, degreeV: 3, spansU: 4, spansV: 2, maximumDeviation: 0.01);
if (sheet is null)
    Console.WriteLine($"Required deviation allowance: {bound:G6}");
```

### Refit a group of patches

When a neighbor must stay fixed, use `GetHeldBoundary` to check whether
the target spline space can represent its boundary curve. A null result
means the requested degree and knots cannot preserve that row. Use
`RefitWithHeldBoundaries` on one chart, or `RefitSharedPatches` when
two or more charts share a whole side.

For example, suppose the end of the first patch in U meets the start
of the second in U. On each side, increasing V walks the seam in the
same direction. Both patches use the same V degree and number of spans.

```csharp
SplinePatchRefitPlan[] plan = [new(left, 3, 3, 2, 4), new(right, 3, 3, 2, 4)];
SplinePatchRefitJoin[] joins =
[
    new(0, SurfaceBoundarySides.MaximumU, 1, SurfaceBoundarySides.MinimumU)
];
var (patches, errors) = BSplineSurface.RefitSharedPatches(plan, joins, 0.01);
if (patches is null)
    Console.WriteLine($"Maximum deviation bound: {errors.Max():G6}");
```

Set `Reversed` when the two varying parameters run in opposite directions.
The lower patch index supplies the shared row. A held corner takes priority.
The fit checks the final rows and reports every patch's bound in input order.
The caller supplies the edge correspondence and installs the new charts
into the body after checking the result.

### Lay out a joint plate

Call `JointPlateLayout.GetJointFrame` with the support frame and two to
six member lines. For each line, call `GetMemberAxes` and measure the
member body in the returned `ToLocal` coordinates. Pass those bounds,
the section dimensions, the outer corner radius and the reach to
`MeasureMember`. Keep the members in input order. The earliest member
owns shared edge length and wins a tie between equal packer gaps.

For a specified hole count, call `FitReaches` and apply each returned
reach to the corresponding member. Check `Short` for members that could
not accommodate the count. Call `CreateOutline` on the fitted members,
then pass the members, its `Boundary` and the pattern to `PlaceHoles`.
Pass the boundary, returned holes and diameter to `CreatePlateRegion`.
The region builder checks each bore against the perimeter and every other
bore. Keep the hole centres and the outer loop in the same joint frame.

For the complete layout, call `JointPlateLayout.CreateJoint` with the
face and member lines. Supply one `JointPlateMeasurement` per member
in the same order and pass the joint, measurements and settings to
`CreateLayout`. Each plate and packer supplies a plane, a profile region
and signed extrusion limits. A drilled joint can produce several separate
regions. Use the returned member indices to locate missing hole lines,
short reaches and gaps too thin to pack. `ArcRefused` and `CutbackLimited`
report changes to the requested outline.

### Measure a sheet extension

On a single curved spline face, the midpoint and the rest of a side can
travel different distances. For example, one common step on an edge
whose generators have lengths 2 and 4 moves its ends by 2/3 and 4/3
when the midpoint moves by one unit. Use `ExtendSheetMeasured` when
the caller needs to distinguish the two results.

```csharp
var growth = sheet.ExtendSheetMeasured(edge, 1, SheetExtensionMeasure.AllAlong);
if (growth.Result.Body is { } extended)
{
    if (growth.MiddleOnly is { } note)
        Console.WriteLine($"Measured at the midpoint ({note.Reason})");
    Console.WriteLine(extended.Edges.Length);
}
```

`ExtendSheet` requests the all-along construction by default. A uniform
spline control net can prove that a single parameter step meets the
distance on every row. Otherwise the solver tries a surface offset and
checks the fitted edge on its support. A successful midpoint fallback
has a `MiddleOnly` note. Pass `SheetExtensionMeasure.AtMiddle` to request
that measurement directly. `BrepOperations.ExtendSheetMeasured` carries
the same outcome through the record conversion.

The offset path supports a rectangular spline trim with straight
geodesic neighbors. The new trim may vary in parameter space.
`UnprovedMovedPieces` counts pieces whose first enclosure stayed open.
Use `GetMovedSheetEdgeWitness` to distinguish an open proof from a
measured tolerance breach. A witnessed excess prevents trim assembly.
The single-face distance choice applies to whole curved sides. A spline
grid uses the selected cell's measurement.

For a whole side of a clamped rectangular spline face, use
`Brep.ExtendSheetByTranslatedStrip` to attach a separate strip. The signed
angle is in radians. Zero follows the outward tangent. At a positive
right angle the ruling follows the face normal. At a negative right
angle it points the other way. The result identifies both faces and
their shared edge. The operation checks whether one translation fits
the sampled rulings along the side.

Use `BSplineSurface.CreateExtensionStrip` to build the strip separately
when the outward direction varies along the edge. Supply the model size
to set the fitting tolerance. For example, a length of 5 at 30° on the
upper rim of a radius-10 quarter cylinder gives an outer radius of 12.5
and an axial rise of about 4.33. The original rim uses the same parameter
range on the strip at V = 0. Evaluate at V = 1 to inspect the far edge.
For a fitted edge the construction checks the displacement at 65 stations.

Call `Brep.ExtendSheetByLawStrip` to attach the strip to one full free
edge of a single clamped spline rectangle. Read `Seam` on the result
to recover the input edge ID. The new face can use extra knots as
the fit refines. Both trims must agree with the seam over its full
parameter range.

To stop the strip on a plane, call
`sheet.ExtendSheetByLawStripToPlane(edge, radians, target)`. The entire
far edge must reach the plane. Parallel rulings can have different lengths
along a skew cut. When the rulings turn, the fitted strip must reach the
plane at a common parameter. The result keeps the original face, even
when the plane crosses it.

### Choose the tangent law and inspect the extended strip

Use `sheet.ExtendSheetFeature(edge, distance, SheetExtensionMode.Tangent)`
for straight rulings along the boundary tangent. Inspect `Result.Status`
and `Result.Body` before using the sheet. On a single curved face,
`Result.ReturnCheck` reports what the intersection test established.
A proven transverse crossing returns `CrossesSource` with no body.
`SelfCrossingUnchecked` leaves the question open. A short continuation
of a hooked sheet can be clear even when a longer strip comes back
through the same face.

The lower-level `ExtendSheetMeasured` accepts a kernel continuation.
`CertifiedSurfaceContinuation.Tangent` reflects the last span.
`CertifiedSurfaceContinuation.Ruled` makes straight generators.
Call `CheckSheetExtensionReturn` on the original sheet to check a
low-level result explicitly.

### Extend two adjacent strips to a corner

Pass the two free end IDs to `Brep.ExtendSheetCorner` on a planar base
with two rectangular side strips. Their attachment edges must meet at
a right angle. The base can have a curved cutout elsewhere on its outer
loop. The cutout stays on the same surface with its original trim.
The shorter strip sets the length of the common seam. A longer strip keeps a
free edge beyond that seam. The result keeps the input face order. The operation refuses
picks that would meet behind the selected ends.

A disconnected sheet can overlap the new free edge without sharing it.
The operation measures reach on the selected component and preserves
the other component's topology. In a portable model, call
`BrepOperations.ExtendSheetCorner` with edge IDs from the input record.
The result includes the radial uses needed to recover the two sides of
the joint.

With a third strip on the opposite side of the base, you can close
one corner and then pick the two free ends at the other. Use the edge
IDs from the first result. The second cut preserves the first seam
and the free tip left above it.

### Inspect the support of a face

Use `ReadFaceControlNet` to see the original spline, including the parts
outside the trims. Set the point budget to the largest net you can display.
The limit applies to the product of the row and column counts. A sphere
with nine rows and five columns needs a budget of at least 45.

```csharp
var read = body.ReadFaceControlNet(face, maxPoints: 1024, convertToFreeform: true);
if (read.Surface is { } surface)
{
    Console.WriteLine($"{surface.ControlPointCountU} × {surface.ControlPointCountV}");
    Console.WriteLine(read.EditRefusal?.ToString() ?? "No trim or knot restriction");
}
else
{
    Console.WriteLine(read.Refusal);
}
```

The default read requires an authored spline. Opt into conversion for a
supported analytic face to inspect its exact spline form. `SameSense` is null on the converted
net because its temporary sheet has no shell orientation. `Ties` groups the controls on a seam
or pole. The same query accepts a portable body through
`BrepOperations.ReadFaceControlNet`. Reading a trimmed patch returns the
whole support. Inspect `EditRefusal` for the first restriction on editing it.

### Replay a face edit

Use `GetFaceControlSurface` to locate the control to move in the editable
chart. In this example the selected support has at least four controls in
each direction. The displacement is in model units.

```csharp
var field = body.CreateFaceOffsetField(face,
    [new SurfaceControlPointOffset(new(1, 2), new Vector3d(0, 0, 0.25))]);
var edited = body.WithFaceOffsetField(face, field);
```

The field stores displacement vectors in a normalized parameter rectangle.
A polynomial patch can receive the same edit after knot insertion or degree
elevation. A weighted patch needs the same normalized basis. A moved side
also needs compatible neighbors. For portable bodies, use
`BrepOperations.CreateFaceOffsetField` and `BrepOperations.ApplyFaceOffsetField`.

For an open knot vector, replay on a polynomial surface can fill the
active endpoints to degree plus one. It can also align a full interior
break. The two pieces keep their distinct one-sided values. Both supports
must admit the added knots inside their full knot vectors and at or
between their active ends. Moving an entire seam requires compatible
neighbors even when a field fits the selected support.

### Refit a spline wall between planar caps

Pass a `BrepFaceRefitPlan` for the wall to `Brep.RefitSplineFaces`.
An exact boundary against an unselected neighbor keeps its edge. A cap can keep its plane
and receive a new trim when the wall needs a different boundary row.
The trim must fit inside the existing chart. The operation bounds the
edge gap on the entire trim. If a valid fit exceeds the distance budget,
`Body` is null and `DeviationBounds` gives the proposed bounds in input
order. An incompatible edge raises `NotSupportedException`.

### Preserve seam continuity when refitting a face

Use `Brep.RefitSplineFacesWithReport` to inspect the new degrees, control counts
and certified bounds for each selected face. Each boundary appears once,
in edge ID order. A held boundary has zero movement. A free boundary has
no angle because it has only one use. Shared edges and closed seams report
the largest normal angle in degrees when a measurement is available.

```csharp
var limits = new BrepRefitContinuityLimits(0.001, Math.PI / 180, 0.01);
var fit = body.RefitSplineFacesWithReport([plan], 0.1, limits);
if (fit.Loss is { } loss)
    Console.WriteLine($"Edge {loss.Edge.Index} opened to {loss.AngleAfterDegrees:G5} degrees.");
else if (fit.Body is null)
    Console.WriteLine($"Certified distance bound {fit.DeviationBounds.Max():G6}");
```

The limits use model units for distance, radians for normal angle and
inverse model units for curvature. Both snapshots use the same limits
at 33 requested stations per edge. The check preserves each measured
order through G2 and omits unresolved stations. Omit the limits to read
the resulting angles without requiring the starting order.

A side split into several edges keeps its whole boundary row, including
the original knots. Every segment must be free or meet an unselected
face. A split along a seam or between selected faces cannot share a fitted
row. A moving edge on an unselected neighbor needs a replacement UV curve
and a bound along its entire length.

A distance miss returns the deviation bounds in request order. A
continuity loss also identifies the first edge whose sampled order
declined. Accept the resulting body only when `fit.Body` has a value.
For a portable body, call `BrepOperations.RefitSplineFaces` with the same
plan and limits. Keep the face IDs from the input record.

### Choose the control net for an offset field

Read `ReadFaceControlNet` with the point limit first. On an authored
spline, check `EditRefusal` even if the read returned a net. The points
describe the whole support. A cropped support can expose control points
outside the visible face. A trimmed triangle on a spline plane therefore
reports `Trimmed`. A face stored as a plane can use its original three or
four edges to construct a Coons patch.

An edit on a complete net can move its neighbor through a matching row.
An unselected planar cap can follow the new spatial boundary with a new
UV trim. A field with a stationary boundary can change the number of
controls after refinement. A moving boundary requires the original row
dimensions so the seam controls still have partners.

### Split one cell of a T-spline

The visible spans of a newly created cage each occupy one unit of its
parameter chart. A 4 × 4 cubic grid has 16 visible cells. The controls
outside the editable rectangle supply the end conditions.

```csharp
var cage = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
var split = cage.SplitCells([new(1.5, 1.5)]);
Console.WriteLine(split.GetCells().Length); // 19
var regular = split.AsOneTensor();
if (regular.IsRegular)
{
    BSplineSurface patch = regular.ToTensor();
    Console.WriteLine(patch.Evaluate(1.5, 1.5));
}
```

Use parameter points strictly inside the cells. Each pick sees the
result of the previous one. A split interpolates new cage positions
and can change the surface near the junction. To export the current
shape, `AsOneTensor` instead extends the existing grid lines and inserts
the missing knots in homogeneous coordinates. If a regular net cannot
be produced within the supported limits, keep the original cage and
inspect `IsRegular` before calling `ToTensor`. Merging removes authored
controls. Save the original snapshot for an exact undo.

### Refine a short part of a spline grid

Use `CreateFlatGrid` for an evaluator grid of odd degree from 1 through
15. The grid limits include the outer frame. They allow up to 4,096 lines
per axis and 1,048,576 index sites.
Use `CreateFlat` for an editable document cage of degree one or three.
When importing a weighted net, pass all four homogeneous components
to `FromHomogeneous` and read them back with `WeightedControls` to
retain the authored numerators.

Use `TSplineSurface3d.Refine` to add a control row or column while
preserving the current shape and chart. A column has constant U. Its
range runs along V. Rows work the other way around. The following cut
passes through one cell of a new cubic cage.

```csharp
var net = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
var local = net.Refine([new TSplineCut(true, 1.5, 1, 2)]);
var before = net.Evaluate(1.25, 1.25);
var after = local.Evaluate(1.25, 1.25);
Console.WriteLine(after.OffsetFrom(before).Length);
var elements = local.GetBezierElements();
Console.WriteLine(elements.Count);
```

A cut can extend past the chosen cells to supply missing support knots or
resolve a crossing between junctions. `IsAnalysisSuitable` tests whether
the horizontal and vertical extensions are disjoint. They intersect even
when only their endpoints touch. A suitable source stays suitable after
refinement. You can also refine a grid that already has crossings.
Check the result before using
an algorithm that requires suitability.

Inspect `GetJunctionExtensions()` to locate the closed ranges by knot-line
index. `GetVertexIndex` returns null where a run passes through a site
without a control. `HasMeshEdge` can still find the segment through it.

Use `EvaluateBlendingFunction` to inspect the unweighted contribution of
one control. For a rational surface, multiply each contribution by its
weight and divide by the sum of the weighted contributions. Use
`TryEvaluateNormal` to read the direction of the cross product of the
two partials. At a singular point the cross product vanishes.

`GetBezierElements()` pairs each source rectangle in `Chart` with a
rational patch in `Surface`. Evaluate the patch at (0.5, 0.5) to get
the point at the center of the rectangle. At a discontinuous knot each
patch uses its own one-sided limit.

### Keep an editable junction or build a sheet

Save a `TSplineSurfaceRecord` to retain the short grid lines, rational
weights and hidden frame. Use the declared type `SurfaceRecord` for JSON
so the next reader can identify the surface from the `tSpline` tag.
This example starts with the split cage above.

```csharp
SurfaceRecord record = SurfaceConverter.ToRecord(split);
var json = JsonSerializer.Serialize<SurfaceRecord>(record);
var saved = JsonSerializer.Deserialize<SurfaceRecord>(json)
    ?? throw new InvalidOperationException("Missing surface.");
var restored = (TSplineSurface3d)SurfaceConverter.ToKernel(saved);
var sheet = BrepPrimitives.CreateTSplineSheet(restored, oneFace: false);
```

The example uses `System.Text.Json`, `TedToolkit.Geometry.Record` and
`TedToolkit.Geometry.Convert`. With the default `oneFace: true`, the
builder first tries to extend short lines into one complete grid. Set
`oneFace` to false for local patches on an irregular cage. Each patch
uses its own unit square. A long side can share separate edges with two
neighbors. The builder checks the common edge against both trims and
refuses a jump across repeated knots. A regular cage yields one face in
its original active parameter range with either setting.

Use `GetNearestControlPointIndex` for a visible control in cage coordinates.
A tie goes to the first control in storage order. `MovePickedControlPointsTo`
resolves all picks before moving any of them. Two hits on the same control
cancel the request. A split can change the indices, so resolve the picks
again after a topology edit. A corner move can also shift controls in the
hidden frame. The 100,000-unit limit applies to each coordinate there too.

### Pull controls to an offset

Use `FormTargetPull.Land` to reach a measured clearance. Supply a batch
measurement that returns the nearest foot and the material side of
each active point. At contact include an outward normal. When a point
lands, the next batch omits it. The final array keeps the original
selection order.

A positive offset is outside a solid. An offset of zero takes the supplied
hits as they are. To pull in a direction, include the direction in
`FormPullStart`. Inspect each return before editing the cage. A miss
reports the closest measured distance to the requested offset. An
unmeasured point has no distance. Neither gives a position to install.

### Use a body as the pull target

Call `FormTargetPull.PrepareBody(body, faces)` once for the controls
that share a target. The optional face selection governs the initial hit.
The offset walk measures against all faces. An unselected face can block
a directed pull. Inspect each start and keep its original control index
when collecting successful starts for a batch.

```csharp
var target = FormTargetPull.PrepareBody(body);
var first = target.Start(point, offset);
if (first.Start is { } start)
{
    var result = FormTargetPull.Land([start], offset,
        target.LandingTolerance, target.Measure)[0];
    if (result.Point is { } landed)
        Console.WriteLine(landed);
}
```

Use a nonnegative offset for a sheet. A solid also accepts negative
offsets toward its interior. A successful landing certifies the measured
point. The surface between the moved controls needs a separate clearance
check.

### Plan edits on a circular cage

For a cage that repeats around an axis, prepare operations with the
correspondence returned by `FormCircularSymmetry3d.Project`. Bind the
correspondence to the current controls before making another edit.

- Use `TryPlanFaceRefinement` on the original oriented quads. A 2 × 1 split
  turns into 1 × 2 on a partner whose local axes turn sideways. A shared
  request uses the larger count on each axis. The plan counts retired
  faces toward the 10,000-slot limit.
- Use `TryExpandCreaseSelection` for edges and corner controls. To
  release a crease pass zero sharpness. Positive sharpness requires an
  edge in the current cage.
- For an offset edit use `FormTargetPull.TryPlanCircularControls`. When
  two selected controls belong to one orbit, the nearest hit sets the
  direction of the edit. Equal distances favor the first pick. Inspect
  the proposed positions and the skipped controls before applying the
  result. Freezing one control holds every partner.

### Check clearance over a Form

Use `FormTargetPull.CheckClearance` after moving a quad cage. Supply
the target body and the cage face indices to check. Share one work
counter across successive attempts. For a plate at Z = 0 and a cage
above it, a positive offset asks for clearance on the outside.

```csharp
int remaining = FormTargetPull.MaximumClearanceLooks;
var answer = FormTargetPull.CheckClearance(body, edited,
    [5], .5, .001, ref remaining);
Console.WriteLine(answer.Answer);
```

`Kept` covers the chosen limit faces, including their interiors.
`Broken` means a measured point or a side classification violates the
request. `Unproven` means the checker reached a limit or could not
certify the target. The current proof accepts complete, flat rectangular
charts with straight borders. The lowest measured position in `Least`
can help locate a problem. Other points can lie closer to the target.

### Repeat a Form around an axis

Call `FormCircularSymmetry3d.Project` with a quad cage, a point on the
axis, its direction and the number of sectors. Supply `sectorControl`
to keep the sector containing that control. Omitting it averages the
rotated copies. The reporting tolerance affects how many points count
as moved or mismatched. The pairing and fold checks use their own limits.

On success, keep the returned cage and its `Symmetry` together. Use
`TryExpandFaceSelection` for a repeated face selection and `TryConstrain`
for absolute control targets. Targets in a shared orbit are rotated to a
common sector and averaged. A control on the axis can only slide along
it. Recompute the correspondence after changing the face layout.

### Smooth cage controls

Use `FormControlCage3d.TrySmoothControls` for a quad cage. For several
levels, pass the shared positions and a `FormCageSmoothLevel` for each
level. Keep the same point IDs at every level and select a point on
only one. Each pass reads the previous positions, so changing selection
order gives the same result.

Choose `FormCageSmoothing.Smooth` to reduce a bump. Use `EvenOut` to
redistribute interior points in their tangent planes. On a rim or crease,
movable points slide along the original chain. Corners and junctions
stay fixed. The output contains only positions that moved more than
1e-9 model units. A stationary edit succeeds with an empty result.
`FormCageOperations.TrySmoothControls` accepts portable coordinates
and returns the changed controls by their original index.

### Choose controls on a refined cage

Use `TrySmoothSelection` to apply pick permissions, mirror pairing and
held boundary points before a step. Each mirror pair shares its larger
picked weight. A held control still contributes to a neighbor's step.

A control on a coarse level looks at its original neighbors even if the
displayed mesh has extra points between them. Pass `TrySmoothRefinedControls`
the current positions and one `FormCageSmoothSelection` per level, from
coarse to fine. Include empty levels so fractional creases decay through
the right number of subdivisions. In each `FormCageSmoothNet`, use
`FirstSteps` to map a directed edge to its first neighbor on the displayed
mesh. Supply the visible skin with the caps removed from filled openings.
A change to a rim or a crease branch holds the control still. The returned moves
use indices into the shared array of current positions.

### Join two spline patches

Call `first.Join(second, SurfaceParameterAxis.U, tolerance)` to attach
the end of the first U domain to the start of the second. The patches
must run the same way across the seam. When their V domains agree, the
join reconciles different interior V knots before combining the boundary
controls. The seam uses the homogeneous average of the two rows. Check
edge coincidence separately. The tolerance controls knot removal.

[Surface point drops](porting/surface-point-drops.md) find nearest,
normal, and tolerance-qualified points on bounded spline surfaces, with
UV parameters and spatial witnesses.

[Global surface-point queries](porting/surface-point-queries.md)
also find farthest points and return distinct normal and contact
components with optional distance bounds.

[Directional surface maxima](porting/surface-directional-maxima.md)
find signed support values and original-surface witnesses over a
bounded UV rectangle.

[Tight surface bounds](porting/surface-tight-bounds.md) enclose
the clipped spline in the world axes, including interior supports.

[Control-net bounds](porting/surface-control-net-bounds.md) enclose all
spline-surface controls in the world axes or a selected basis, with optional padding.

[Partial control-net statistics](porting/surface-control-net-statistics.md)
report the supporting corners, boxes, chord heights, and turning angles over a UV rectangle.

[Full control-net variation](porting/surface-control-net-variation.md) adds
diagonal chord heights to capture twists between straight rows and columns.

[Sampled surface variation](porting/surface-sampled-variation.md) estimates
chord heights and turning from evaluated positions over a UV rectangle.

[Surface normal bounds](porting/surface-normal-direction-bounds.md) estimate
the angular range of oriented normals from samples and control-net edges.

[Spline isocurves](porting/surface-isocurves.md) extract an exact
polynomial or rational section at a fixed U or V, with optional clipping.

[Surface parameterization](porting/surface-parameterization.md) maps UV
domains affinely, swaps the axes, and reverses either axis while preserving
the surface geometry.

[STEP surface derivatives](porting/step-surface-derivatives.md) evaluate
cylinders, cones, spheres, tori, and spline revolutions through third order
and convert between their STEP and rational spline coordinates on full and
partial sweeps.

[STEP surface point queries](porting/step-surface-point-queries.md) find
distance extrema, normal points, and contacts in the original STEP rectangle.

[Surface extraction and splitting](porting/surface-clipping.md) produce
rectangular patches and shared-edge pieces in the original UV coordinates.

[Surface knot insertion](porting/surface-knot-insertion.md) refines either
parameter axis from an explicit list, a knot count, or sampled isocurve distance.

[Surface knot removal](porting/surface-knot-removal.md) simplifies either
axis within a shared model-space tolerance and preserves protected knots.

[Surface degree elevation](porting/surface-degree-elevation.md) raises
either degree while preserving the original parameterized surface.

[Surface degree reduction](porting/surface-degree-reduction.md) lowers
the degree on selected axes within a shared model-space tolerance.

[Surface measures](porting/surface-measures.md) report control-polygon
lengths, midpoint chord sizes, and sampled first-partial lengths.

[Mixed surface derivatives](porting/surface-derivatives.md) evaluate
rectangular or total-order partials with independent U and V knot sides.

[Cross-boundary derivative curves](porting/surface-boundary-derivative.md)
represent the first partial along any of the four sides as a spline.

[Surface boundary replacement](porting/surface-boundary-replacement.md)
replaces an edge and tapers the change over a chosen band.

[Surface grid fitting](porting/surface-grid-fitting.md) interpolates or
approximates rectangular point samples with a tensor-product spline.

[Bicubic grid interpolation](porting/surface-bicubic-interpolation.md)
estimates Akima or Bessel tangents from samples and supports prescribed tangent planes.

[Grid interpolation with boundary tangents](porting/surface-tangent-fitting.md)
supports explicit UV sites, closure tangents, and prescribed first partials.

[Grid interpolation with prescribed edges](porting/surface-boundary-interpolation.md)
fits samples within four polynomial boundary curves on compatible bases.

[Toleranced grid fitting](porting/surface-grid-tolerance.md) reduces
the control net of a rectangular sample grid within a model-space error budget.

[Scattered point fitting](porting/surface-scattered-fitting.md) assigns
UV coordinates by plane projection and fits a clamped surface with a fixed-size control net.

[Polynomial approximation of rational surfaces](porting/surface-polynomial-approximation.md)
fits a bicubic spline over the original UV rectangle.

[Curves on surfaces](porting/curve-on-surface.md) evaluate a UV spline
on its source patch with one-sided derivatives through third order, surface
partials, normals, tangent rates, continuity at break parameters, spatial spline
approximation, approximate bounds, point drops, and normal and lateral gap
estimates. They support extraction,
reversal, affine reparameterization, spatial transforms, reflections, and
parallel and perspective plane projection. Endpoint edits can retain the
surface constraint or produce a deformed spatial spline.

[Surface-normal crossings](porting/surface-projected-crossings.md) find
pairs whose displacement is perpendicular to the supporting surface.

[Curve drops onto spline surfaces](porting/surface-curve-drops.md) trace
regular normal projections over a whole source interval or return the
pieces inside a bounded UV rectangle. Traces along a closed seam can
retain both UV representations. The `AllClosest` overloads trace
equivalent closest starting branches. Given a starting UV point, the seeded
isocurve operation can return a straight UV trace in the source
parameterization.

[Curve lifting](porting/surface-curve-lifting.md) traces a UV spline on
a spline or STEP surface and builds a spatial spline with one-sided derivatives at creases.
`BrepPrimitives.CreateTrimmedSurfaceSheet` builds a sheet from ordered spatial
loops on a spline surface. It certifies the recovered UV trims and divides
periodic seam crossings into patches with shared edges. An uncut hole stays
in its containing patch. See the [SolidCore port ledger](porting/solidcore.md)
for the covered cases.

[Four-boundary subsurface fitting](porting/surface-subsurface.md) fits
a spline patch inside four supplied edges and can return a map back to the source UV domain.

[Interpolating lofts](porting/surface-loft.md) build polynomial or rational
spline surfaces through ordered cross sections with optional first-derivative seam matching.

[Approximate lofts](porting/surface-approximate-loft.md) fit ordered
sections within a model-space tolerance or with a fixed longitudinal control count.

[Spine lofts](porting/surface-spine-loft.md) place sections in transported
frames and interpolate with optional spine-based derivative constraints.

[Guided lofts](porting/surface-guided-loft.md) interpolate ordered
sections with optional exact boundary rails, C1 or G1 end conditions,
and rail-aware knot simplification.

[Bilinear Coons patches](porting/surface-coons-patch.md) fill a
four-sided boundary of B-spline or NURBS curves with a spline surface.

[Coons patches with transverse derivatives](porting/surface-coons-derivatives.md)
add first-partial fields along four polynomial boundary curves.

[Cross-boundary derivative strips](porting/surface-derivative-strip.md)
construct a linear strip from a boundary and a constant or varying transverse field.

[Cross-boundary fields from endpoint data](porting/curve-cross-boundary-field.md)
build the transverse vector field from a spline boundary and its endpoint frames.

[Cross-boundary field fitting](porting/curve-cross-boundary-approximation.md)
sets the endpoint rates of an existing polynomial field using angularly controlled refinement.

[N-sided patch fans](porting/surface-n-sided-patch.md) fill polynomial
spline loops with Coons patches that meet along radial seams.

[Supported corner fans](porting/surface-coons-derivatives.md#supported-corner-fans)
can keep the original rim curves and close prepared openings in a B-rep shell.

[Fitted cross-boundary derivative fields](porting/surface-boundary-field-fit.md)
interpolate the transverse partial of a surface with optional endpoint vectors and twists.

[Point-cloud surface shaping](porting/surface-cloud-shaping.md) deforms
a spline interior while preserving selected boundary derivative orders.

[Derivative-constrained shaping](porting/surface-derivative-shaping.md)
reuses a prepared solve to displace surface positions and mixed partials.

[Boundary-constrained point-cloud fitting](porting/surface-boundary-cloud-fit.md)
constructs the starting patch from four boundary curves and optional transverse partials.

[Surface parameter extension](porting/surface-parameter-extension.md)
continues or appends boundary spans and supports point and derivative evaluation outside the original domain.

[Surface distance extension](porting/surface-distance-extension.md)
estimates exterior parameters from cross-section lengths and extends selected edges.

[Gordon surfaces](porting/surface-gordon.md) blend two intersecting
families of spline curves into a polynomial surface.

[Swung surfaces and translational sweeps](porting/surface-tensor-sweeps.md)
combine a spline profile and trajectory on their original parameter domains.
Swung sheet construction normalizes a set of trajectory and profile pairs
and builds B-rep faces with periodic seams.

[Planar profile offsets](porting/composite-offsets.md#closed-planar-profiles)
build inset, expanded, and annular sheets from closed contours.

[Oriented sweeps](porting/surface-oriented-sweep.md) carry a spline
section along a trajectory using transported frames and optional axis scales.
They can retain the trajectory as an exact surface isocurve.

[Multi-profile sweeps](porting/surface-profile-sweep.md) align and blend
an intersecting network of ordered profiles and rails in local frames.

[Sample-based knot removal](porting/surface-sample-knot-removal.md)
simplifies polynomial and rational surfaces using a prescribed parameter grid.

[Surface offsets](porting/surface-offset.md) translate planar patches,
offset profiles of revolutions and perpendicular extrusions, or fit signed
normal displacements on free-form spline surfaces.

[Geodesic curve offsets](porting/curve-geodesic-offset.md) follow a
surface for a fixed arc length to either side of a guide.

[Spline-surface normals](porting/surface-normals.md) provide oriented
normals, local limiting directions, and averaged pole normals.

[Surface curvature](porting/surface-curvature.md) gives the fundamental
forms, signed principal curvatures and directions, and normal sections.

[Local surface shape](porting/surface-shape.md) classifies isoparametric
bending, compares second-order shape, and projects vectors into the UV tangent basis.

[Spline-surface knot continuity](porting/surface-continuity.md) reports
knot multiplicities, measured continuity, crease knots, and continuous UV rectangles.

[Spline-surface poles](porting/surface-singularities.md) classify exact
and approximate pole sides and the singular directions at a parameter.

[Spline-surface seams](porting/surface-seams.md) check closure,
periodicity, and equivalent UV points across closed boundaries.
`SeamContinuityQueries.GetNormalAngleEnclosure` bounds the largest acute
normal angle along a seam at the local nearest points on its two supports.
`IsNormalAngleWithin` checks an angle limit with a configurable piece budget.
`BSplineSurface.CreateCoonsPatch` accepts transverse derivative fields for
four polynomial boundaries. Set `CoonsBoundary.IsFaceSide` to give a body
face's field priority in the corner twist calculation.
`BSplineSurface.CreateCoonsCornerPatch` builds the fields from adjoining
spline supports and certifies face-side candidates over each original edge.
`BrepPrimitives.CreateCoonsCornerSheet` keeps the original spatial edges
and `ExactRoundBuilder.TryClosePreparedCoonsCorner` uses the retained
shell's edge trims to close a prepared four-edge opening.
`BrepPrimitives.CreateNSidedCornerSheet` makes a supported fan with shared
radial edges for loops of five or more sides.

[Coons patch construction](porting/surface-coons-derivatives.md)

[Spline-surface degeneracy](porting/surface-degeneracy.md) classifies point-sized
and curve-like patches and locates flat corners with parallel tangents.

[Spline-surface planarity](porting/surface-planarity.md) reports a candidate plane
and control-net deviation, and checks local flatness from principal curvatures.

## Intersections and spatial queries

[Bounded spline-pair intersections](porting/curve-pair-intersections.md)
return isolated crossings and tangencies with their parameter pairs,
residuals, and sides. Straight and curved coincidence return paired
interval endpoints in the original spline parameterizations. The same result
type also represents ordered self-intersections within one spline domain.

[Curve list deduplication](porting/curve-deduplication.md) preserves
the first survivor for each sampled match after intersection.

[Directed curve gaps](porting/curve-gap.md) estimate the largest
closest-point separation over bounded intervals. The result includes both
evaluation witnesses, traversal order, and optional early-exit status.

[Directed curve-to-surface gaps](porting/curve-surface-gap.md) measure
the largest sampled distance to a bounded spline surface and return the
curve parameter, surface UV, and both spatial witnesses.

[Curve and surface intersections](porting/curve-surface-intersections.md)
return isolated contacts and overlap intervals with curve and surface parameters.

[Curve and B-rep intersections](porting/curve-brep-intersections.md)
clip contacts to trimmed faces and retain the contributing faces for each spatial hit.

[Coincident section trimming](porting/coincident-sections.md) retains
one spline interval in its original parameterization after detecting retraces.

[Projected curve-pair minima](porting/projected-curve-pairs.md) find
closest pairs in a projection plane while returning the original spatial
points. Clipped domains and equal-distance parameter ranges are supported.

[Projected curve-pair maxima](porting/projected-curve-maxima.md) find
farthest pairs on clipped domains, with a distance band, optional lower
bound, and ranges for supported equal-distance configurations.

[Spatial curve-pair extrema](porting/spatial-curve-extrema.md) find
closest and farthest pairs in three dimensions, including skew segments,
clipped endpoints, and equal-distance ranges for supported configurations.

[Spatial common normals](porting/spatial-curve-normals.md) find pairs
whose connecting displacement is perpendicular to both spline tangents,
including distance saddles and continuous correspondences.

[Spatial fixed-distance pairs](porting/spatial-curve-at-distance.md)
find curve pairs at a specified three-dimensional distance with a connector
normal to the second spline. Supported continuous results include parallel
segments, coaxial arcs, and spherical or cylindrical receivers.

[Signed pivot minima](porting/signed-pivot-curve-pairs.md) minimize
signed rotation between equal-radius projected witnesses around a pivot,
with a closed half-plane constraint on the second spline.

[Signed connector angle minima](porting/signed-angle-curve-pairs.md)
choose bounded endpoint, corner, and tangent contacts by the signed
direction of their projected connector.

[Spatial signed directed minima](porting/spatial-signed-curve-pairs.md)
find curve pairs aligned along a spatial direction and compare their
signed longitudinal separation, including continuous projected matches.

[Orthogonal projected intersections](porting/projected-curve-intersections.md)
find spline pair and self-intersections, with original spatial witnesses for
isolated contacts, shared traces, and spans that project to a point.

[Rotated-plane intersections](porting/rotated-curve-intersections.md)
use a rotation axis and perpendicular in-plane direction to specify the
projection plane for the same point and range queries.

[Perspective projected intersections](porting/perspective-curve-intersections.md)
preserve source parameters through perspective projection and return point and
range contacts on finite projected spline intervals.

[Projected bitangents](porting/projected-bitangents.md) find common
tangent lines with spatial witnesses, one-sided contacts, and straight contact spans.

[Directed curve-pair minima](porting/directed-curve-minima.md) find
the shortest projected connectors parallel to a specified direction.
Results include clipped witnesses and continuous equal-distance ranges.

[Directed curve-pair maxima](porting/directed-curve-maxima.md) find the
longest aligned projected connectors, with a distance band and optional lower bound.

[Signed directed curve-pair minima](porting/signed-directed-curve-minima.md)
rank aligned connectors by signed longitudinal separation and accept negative upper bounds.

[Analytic point queries](porting/analytic-point-queries.md) find nearest,
farthest, normal, and tolerance-qualified points on lines, circles, and conics.

[B-spline point queries](porting/spline-point-queries.md) add prescribed
distance, one-sided knot solutions, and equidistant intervals to the same API.

[Projected point queries](porting/projected-point-queries.md) evaluate
B-spline distance extrema in a plane and return the original spatial points.

[Projected tangent queries](porting/projected-tangents.md) find B-spline
tangent lines through a target after orthogonal projection.

[Planar directed point queries](porting/directed-point-queries.md) find
unsigned and signed distance extrema along the projected line through a target.

[Spatial directed point queries](porting/spatial-directed-points.md) rank
approaches to a 3D line by signed distance and find forward ray hits.

[Local point queries](porting/local-point-queries.md) use a starting parameter
to find a nearby distance extremum, normal, intersection, prescribed-distance point,
or spatial line or ray approach.

[Point drops](porting/curve-point-drops.md) combine a seeded local search,
a global fallback, and optional snapping to a curve endpoint.

[Curve-plane queries](porting/curve-plane-queries.md) find isolated contacts
and coplanar intervals, classify the source domain, and trim the positive pieces.

[Curve joining](porting/curve-joining.md) assembles oriented spline
segments and joins straight line intervals while preserving their analytic parameterization.

## Geometry and numerical foundations

The [parameter interval](porting/parameter-interval.md) covers one-dimensional bounds and interval operations. The [periodic interval](porting/periodic-interval.md)
adds a directed domain with a seam and supports unions, intersections, and differences. The
[coordinate frame](porting/coordinate-frame.md) covers right-handed placement,
local and world mappings, reflection, rotations, and matrix exchange. The
[general transform](porting/general-transform.md) also handles nonuniform
scaling, nonorthogonal bases, singular plane projections, and transformed bounds.

[Two-dimensional bounds](porting/bounds-2d.md) provide rectangular parameter
domains, including classification, periodic intersections, and line clipping.

[Three-dimensional bounds](porting/bounds-3d.md) provide axis-aligned
boxes, line intersections, and spatial queries. [Pseudoboxes](porting/pseudobox-3d.md)
extend spatial bounds to rotated, skew, and left-handed bases, with geometric
projection and axis-aligned circumscription.

[Polynomial roots](porting/polynomial-roots.md) covers quadratic, cubic, and
quartic equations. [Dense matrix operations](porting/dense-matrix.md) include
LU and singular value factorizations, linear and least-squares solves, and
symmetric eigensystems. [Gauss–Legendre quadrature](porting/gauss-legendre.md)
provides integration rules up to 40 nodes.

[Numerical integration](porting/numerical-integration.md) covers adaptive
scalar integration, ODE stepping, and polynomial interpolation and extrapolation.

[Scalar local solving](porting/local-solver-1d.md) provides bracketed
root and extremum searches and bounded or periodic Newton iteration.

[Multidimensional local solving](porting/local-solver-nd.md) provides
Newton iteration over parameter domains and finite-difference Jacobians.

[Spatial trees](porting/spatial-tree.md) provide ordered bounding-box
hierarchies and an index for geometric queries. [Surface subdivision](porting/surface-subdivision.md)
adds UV neighbors and trim-state propagation.

[Directional enclosures](porting/polar-box.md) bound directions on the unit sphere and
support angular projection, enclosure combinations, and separation queries.

[Global solver traversal](porting/global-solver.md) prunes spatial branches and passes
surviving node tuples to local solvers.

[Solver solutions](porting/solver-solutions.md) store endpoints and object parameters,
and support ordered accumulation of point and range results.

[Line, segment, and plane queries](porting/line-geometry.md) compute closest points,
intersections, and geometric projections.

[Triangle and planar geometry](porting/planar-geometry.md) adds triangle distance,
signed polygon area, plane bounds, and skew-basis coordinates.

[Point-set fitting](porting/point-set-fitting.md) provides centroids,
least-squares lines and planes, and residual-based classification.

[Plane intersections and spheres](porting/plane-sphere.md) provide
two- and three-plane intersection, four-point sphere construction, and
minimum enclosing spheres with boundary support indices.

## Evaluate a curve

```csharp
using TedToolkit.Geometry;

var curve = new BSplineCurve(
    degree: 2,
    controlPoints: [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
    knots: [0, 0, 0, 1, 1, 1],
    weights: [1, Math.Sqrt(0.5), 1]);

Point3d point = curve.Evaluate(0.5);
var (_, derivative) = curve.EvaluateWithDerivative(0.5);
var refined = curve.InsertKnots([0.25, 0.75]);
var (left, right) = refined.Split(0.5);
```

Omit weights for a polynomial curve. Provide the expanded knot vector and Cartesian control
points. The constructor copies its input. The evaluation domain includes both endpoints.
The derivative is with respect to the input parameter. At an interior knot the API uses the
right span, and at the final endpoint it uses the left span. A stationary point has a zero derivative.
Knot insertion returns a new curve with an expanded control polygon and the
same parameterized shape.
Use `BSplineCurve.CreateUnclamped` when the knot vector extends beyond the
active domain. At an interior knot, pass `SplineKnotSide.Left` or
`SplineKnotSide.Right` to select a one-sided point or derivative. Use
`BSplineCurve.FromControlNet` for an interior break of multiplicity degree plus one.

A `BSplineSurface` takes expanded knots for both directions and a flat control grid with
V varying fastest. Use `Evaluate(u, v)` for the position and `EvaluateWithDerivatives(u, v)`
for the position and the two first partial derivatives.
