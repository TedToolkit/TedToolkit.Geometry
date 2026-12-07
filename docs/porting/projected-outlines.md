# Projected outline cleanup

`PlanarOutline` operates on the planar pieces of a projected edge or
silhouette. `PlanarOutlineOperations` exposes the same operations over
portable records. Both use the existing line, conic and spline definitions.
An outline arc carries its center and endpoints so snapping can preserve
the exact endpoint used by neighboring pieces.

`TidyStretch` omits isolated points and splits clamped rational quadratic
splines at double knots. Each span divides its middle weight by the
geometric mean of the endpoint weights. `TidySilhouette` retains the original piece types for
points and generic splines. Both operations reduce edge-on conics to their
sampled line extents, convert circular conics to counterclockwise arcs and
join successive arcs on the same circle.

`SnapSharedEndpoints` picks the first earlier endpoint within the gap.
`MergeCoincident` unions collinear intervals in their first line's
direction and keeps the first occurrence of a coincident curve.
Complementary arcs stay distinct even if their endpoints are close.
`IsNear` tests lines, circles and arcs analytically. For conics and
ellipses it measures distance to sampled chords with the native allowance.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/PlanarOutlineTests.cs)
compare [pinned Rust observations](../../tests/Reference/geometric_queries.solidcore.json)
for normalization, endpoint order, coincident pieces and proximity.
They also serialize the added record variants and read spline records
that omit the fit-point and periodic flags.

## Directional edge outlines

`Brep.GetOutlineStretches` samples each intrinsic edge interval in 32
equal steps. An edge contributes where its two incident faces have
opposite facing states. Solid faces use the outward material side. A
sheet border contributes where the face's last stored shell use faces
the query direction, following the record query. Wires and single-face
seams have no outline intervals. Edges bounding more than two distinct
faces are refused.

The classifier evaluates incident normals at each sample. For grazing
normals it projects two nearby probes onto the support and uses the
stronger lean. A change in facing is bisected in the original edge
parameter. Intervals within the native endpoint band snap to the original
edge end. A shorter transition entirely between neighboring samples can
be missed.

`Brep.ProjectOutlineEdges` uses the projection frame's Z axis for facing
and projects each retained interval into its XY plane. The result groups
normalized pieces under their spatial edge ID and parameter interval.
The Ops entry points accept portable B-reps.

The [B-rep outline tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/BrepOutlineTests.cs)
compare pinned Rust geometry from axial and oblique box views, cylinder
rims, an oriented sheet and a saddle with partial boundary intervals.
Independent tests check exact source interval evaluation and planar
readback.

## Analytic face silhouettes

`Brep.ProjectFaceSilhouettes` traces the two perpendicular generators of a
cylinder, the tangent generators of a cone and the great circle of a sphere
in an orthographic frame. It groups patches on the same analytic support and
unions their retained intervals under the first face ID. The projection uses
the frame origin and its X and Y axes. The portable Ops entry point returns
the resulting lines, arcs and circles as planar curve records.

The trim search uses uniform curve samples and probes near sampled spatial
boundaries, then bisects membership changes. It tests the original spline
chart and UV trim region and admits the boundary within model-space roundoff.
A narrow interval between all probes can be missed. The curve support is
analytic and the trim endpoints are numerical. The results include both
visible and hidden curves. Horn and spindle tori are listed in
`UnsupportedFaces`. Freeform contours require an explicit opt-in.
The orthographic occlusion query can use the traced curves as split candidates.

The [TUnit cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/FaceInteriorSilhouetteTests.cs)
compare 11 views with [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json).
The comparison uses line endpoints and circular centers, radii and angular
coverage. It includes axial and oblique views, cylindrical and spherical
sectors, a pointed cone and a widening frustum. The managed result represents
the circle directly where the native projection returns several conic spans.
The angular comparison allows for the native trim chords' boundary tolerance
and also checks the spherical sector against its authored angles.

The four-patch sphere uses the Kernel entry point in the differential test.
Its procedural cap trim is currently outside the portable Record schema.
The remaining fixtures check agreement after a portable round trip. TUnit
also checks projection-frame translation, unsupported faces and cancellation.

## Ring torus silhouettes

The torus revolution equation gives two azimuths for each admissible profile
station. Solving for the profile intervals preserves the narrow branches
near an axial view. The chord search subdivides each branch using midpoint
deviation in model space. An oblique silhouette is returned as a degree-one
planar spline. `MaximumSampledDeviation` reports the largest measured
spatial midpoint deviation on its source track, including before trimming
and orthographic projection.

Axial views return the two concentric circles. Transverse views return the
projected equator diameters and the two meridian circles. The managed
transverse meridians use their exact circle support. Circle intervals on
either side of a closed parameter seam join into one arc. The same trim
membership checks apply to ring tori and the other analytic supports.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/ToroidalSilhouetteTests.cs)
compare seven [pinned Rust views](../../tests/Reference/geometric_queries.solidcore.json)
through the portable API. They measure distance to the native tracks for
axial, reversed axial, transverse, oblique, nearly axial and sector views.
Independent geometry checks solve the tangent equation at different
azimuths, including a view close to transverse.

## Freeform spline silhouettes

The Kernel and portable Ops overloads of `ProjectFaceSilhouettes` accept
`includeFreeform: true`. The default follows SolidCore by listing
unrecognized spline faces in `UnsupportedFaces`. An enabled search can
complete with no contour when the view has no facing change.

The search evaluates the facing sign on a 128-by-128 grid over the face's
UV bounds. It bisects crossings and uses the center sign to resolve cells
with four crossings. The joined spatial chords follow the same parameter
intervals as their UV polylines. Clipping in the face's UV chart preserves
inner-loop gaps and avoids selecting a different sheet of an overlapping
support. The projected result uses degree-one splines. The reported
deviation is measured by refining samples across chord midpoints and can
be zero for a sampled curve. Singular sites, roots that only touch zero,
and loops smaller than a grid cell can escape the search.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/FreeformProjectedSilhouetteTests.cs)
compare five [pinned Rust views](../../tests/Reference/geometric_queries.solidcore.json)
for a trimmed bowl, an interior hole, a reparameterized rational chart,
a closed interior contour, and a view with no contour. They also check
the geometric gap across the hole, the closed curve against its analytic
equation, the default exclusion, and cancellation.

## Projected track cuts

`ProjectedCurveTracks.FindCuts` partitions bounded spatial curves at
orthographic contacts. The result contains one sorted array of source
parameters per track, including both interval endpoints. It covers
isolated crossings, tangencies, self-crossings and the endpoints of
coincident runs. An edge that projects to a single point contributes
only its intrinsic boundaries.

The search rejects disjoint projected control hulls and uses the managed
spline contact solver for candidate pairs. An analytic circle or ellipse
retains its angular parameter through inverse mapping of the rational
spline witness. Adjacent overlap intervals join when they continue on
both tracks. Close cuts coalesce when the source parameters and spatial
positions agree. The Ops entry point accepts portable curves.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/ProjectedTrackCutTests.cs)
compare [pinned Rust contact counts and cut locations](../../tests/Reference/geometric_queries.solidcore.json)
for crossing lines, a reversed overlap, a shallow circular arc crossing
a line twice, a self-crossing polyline, disjoint lines and a wire crossing
the outline of an occluder. Independent checks cover tangency, a reversed
elliptical arc, coincident polyline stations, and cancellation.

## Orthographic occlusion

`OrthographicOcclusion.Classify` accepts bounded spatial tracks and a scene
of occluding B-reps already in world coordinates. Its portable Ops counterpart
accepts the same scene as records. The orthographic frame's Z axis points
toward the observer. Each result interval retains the original curve parameter
and carries a visible, hidden or uncertain classification.

Projected boundary and face-silhouette contacts supply candidate cuts.
Five interior rays classify each interval. Changes between samples are
bisected and consecutive equal states join. A definite interior hit on a
closer face hides a sample. Grazing hits, trim boundaries and small
separations between different supports contribute uncertainty. Incident
faces can be supplied per track for the own-face ray margin. The trim
query preserves visibility through holes. When a freeform face is excluded
or its trims cannot be read, its forward support bounds contribute
potential occlusion.

Recognized cylinders, cones, spheres and ring tori provide ray roots
before the trim query. The forward interval excludes contacts at the
ray origin and the cone rejects its opposite nappe. The torus search
clips the ray to axial and radial shell intervals and refines crossings
of the signed tube distance without expanding a quartic. Candidate
points are inverted on the stored spline chart before trim classification.
The general spline contact search handles unsupported surfaces and
unresolved root searches.

The [TUnit cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicOcclusionTests.cs)
compare [pinned Rust visibility intervals](../../tests/Reference/geometric_queries.solidcore.json)
for a rectangular sheet, a window, a boundary-aligned wire, a near-depth
wire, multiple occluders and a sphere. They also check the own-face margin,
the optional freeform path and cancellation.

The [analytic ray tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicAnalyticRayTests.cs)
compare [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json)
at eight tracks for cylindrical crossings, tangencies and misses,
the cone flank and its trimmed extent, the ring hole and the tube.
Three managed regressions check the two transverse root distances
using the thin-ring ranges and tolerances from the native HLR suite.

This query classifies caller-supplied tracks. The scene entry point below
can enumerate the tracks from rigid placements.

## Orthographic scene projection

`OrthographicScene.Project` accepts reusable bodies, a list of rigid
placement frames, and an orthographic projection frame. The Ops entry point
accepts portable B-rep and placement records. An edge or face ID refers to
its original definition. Each output line also carries its placement index,
and each piece carries its source interval, visibility and planar geometry.
Depth classification uses the scene's collected edges and silhouettes.

Single-face and coincident-support seams are omitted. Two differing supports
that meet tangentially contribute a tangent edge unless
`OmitTangentEdges` is set. A silhouette keeps the incident faces of its
support set and applies the sampled-deviation margin when casting rays.
The result gives the face and placement IDs for unsupported contours.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicSceneTests.cs)
compare [pinned Rust scene output](../../tests/Reference/geometric_queries.solidcore.json)
for an oblique box, a translated sphere and a definition used at two rigid
placements. They check projected geometry, visibility, original source
intervals and placement order. Additional tests exercise tangent edges,
freeform opt-in, missing definitions and cancellation.

## Coincident projection coverage

`OrthographicScenePiece.IsCovered` marks an entire projected portion
covered by coincident geometry. A visible piece can cover hidden or
uncertain portions. The first visible or hidden line retains precedence
over later duplicates of the same visibility. The flag travels through
the portable Ops result with the source interval and geometry.

The query samples the projected curve along its knot spans and refines
chords where their deviation exceeds the scene-scale allowance. A grid
indexes candidate chords for the distance tests. Every checked point
along the piece must be covered, including interior points, so coincident
fragments can jointly cover a continuous run and gaps above the sampling
resolution are retained.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicSceneCoverageTests.cs)
compare [six pinned Rust scenes](../../tests/Reference/geometric_queries.solidcore.json)
for visible and hidden duplicates, boundary uncertainty behind the
front projection, coincident circles, a gap and adjacent pieces whose
union covers a line. They compare coverage counts and visibility per
rigid placement and verify that covered pieces retain their geometry.

## Excluded-face shadow intervals

An excluded face contributes its projected support box and nearest depth.
The managed query clips each track to the four screen-side half-spaces and
the half-space behind that depth. The spline plane solver supplies the cut
parameters. Conic cuts are converted back to the original angular interval.
This recognizes thin boxes and curves that enter a box between sampling
stations. Joined shadow intervals convert visible portions to uncertain.
A definite hit by another face retains hidden visibility.

The [TUnit cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicShadowTests.cs)
compare the box crossing, in-front path and edge-on arc with
[pinned Rust](../../tests/Reference/geometric_queries.solidcore.json).
The depth-dip and definite-hit fixtures also compare visibility witnesses.
C# solves the depth boundary on the track, so it can retain visible
neighboring intervals where the native chord bounds conservatively
extend uncertainty. TUnit verifies those intervals with the authored
quadratic's exact roots and the occluder's screen boundary.

## Scene limits and repeated placements

`OrthographicSceneOptions.MaximumTracks` and `MaximumRays` default to
100,000 tracks and 20,000,000 visibility rays. The placement limit is
100,000. The query checks drawable edges before tracing silhouettes.
Every emitted placement track counts toward the track limit. Every
depth classification, including a bisection sample, counts toward the
ray limit. A limit failure reports the kind and maximum through
`OrthographicSceneLimitException`.

Silhouette tracing is shared when placements reference the same definition
and have the same view direction in its local frame. The resulting spatial
curves are rigidly mapped to each placement. Source indices and visibility
remain specific to each instance.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicSceneBudgetTests.cs)
compare [pinned Rust limits](../../tests/Reference/geometric_queries.solidcore.json)
for a rectangle using its exact track and ray budgets, repeated placed
silhouettes, an empty scene, excess placements and cancellation. They also
check rigid geometry and visibility through the portable scene API.

## Scene coordinate recentering

The projection anchors each referenced body at the midpoint of its vertex
box. The placed enclosures determine a second anchor for the whole
scene. Track construction, visibility and coverage use these local
coordinates. Readback shifts the planar geometry into the caller's
view frame, including its origin. The eight corners of each placed
enclosure must lie within 10¹² model units of zero along every world axis.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicSceneCenterTests.cs)
compare [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json)
for an oblique cylinder, both as a far placement and as a definition
modeled far from zero. They compare visibility, coverage, intrinsic
intervals and planar geometry under the displacement. Extent cases cover
both signs, an enclosure that crosses the limit while its placement
origin reaches the limit, and a value outside the working range.

## Scene trim sampling

`OrthographicSceneOptions.TrimSamplesPerSpan` accepts 1 to 4,096
subdivisions of each boundary curve span and defaults to 256. Straight
spans use one equivalent chord. The query measures the midpoint's
deviation from each chord and builds a local bounding hierarchy per
edge. Adjacent faces share the edge's samples. Rigid placements reuse
the definition's boundaries by mapping each ray hit to its local frame.

A ray hit within twice the face's maximum sampled deviation plus its
boundary tolerance contributes uncertainty. For affine planar faces,
the ray intersects the supporting plane before the query checks the
sampled boundary and the authored UV region. This also admits uncertain
hits just outside the trim. Analytic silhouette clipping uses the
sampled boundary as a tolerance check. Inside and outside membership
uses the authored UV region.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicTrimSamplingTests.cs)
compare [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json)
for a circular occluder at the minimum, default, and maximum densities.
They cover an interior hit, an exterior hit, a hit far from the
boundary, a rotated placement, and invalid sample counts.

## Scene projection workers

`OrthographicSceneOptions.MaximumWorkers` defaults to calling-thread
execution. Set it to zero for automatic parallelism or to a positive
limit capped at 64. `WorkerScheduler` can supply a .NET task scheduler.
An explicit limit of one executes on the calling thread. Automatic
parallelism keeps small phases on that thread.

Distinct silhouette requests, projected track preparation and crossings,
shadow and visibility work, and coverage sampling run in indexed phases.
The output and coverage precedence follow scene order. Track, ray and
coverage sample budgets are shared across all workers. Cancellation or a
work failure ends the phase without returning a partial drawing.

The [TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/OrthographicWorkersTests.cs)
compare [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json)
for a sphere and coincident panels, cancellation initiated during a
parallel phase and aggregate budgets for four separated panels. They
also compare the complete portable C# drawing in serial, automatic and
explicit parallel modes with a caller-supplied scheduler.
