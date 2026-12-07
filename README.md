# TedToolkit.Geometry

TedToolkit.Geometry is a standalone, double-precision geometry kernel for .NET 10.
It gives CAD and modeling applications a pure C# library with idiomatic APIs and no
external runtime dependencies. Its role is comparable to that of
[SolidCore](https://solidcraft.io/solidcore/) in SolidCraft.

## Geometry kernel scope

The [pinned SolidCore revision](solidcore-pin.json) is the sole target for feature
parity, the source for algorithms, and the native conformance reference. The scope
covers curve and surface algorithms, B-rep topology, solid modeling, geometric
queries, and tessellation. Tessellation returns mesh data that host applications
can consume. TUnit ports applicable Rust regressions and checks native results
alongside independent geometric invariants.

The [five C# modules](docs/architecture/geometry-kernel.md) separate kernel
computations, portable records, conversion, operations, and tessellation. The
first [hollow-cylinder regression](docs/porting/hollow-cylinder.md) exercises
all five modules against SolidCore and closed-form geometric invariants.

Host applications own visualization and interaction, including viewports, rendering,
camera controls, and interactive CAD tools.

The current preview evaluates non-periodic 3D B-spline and NURBS curves and
tensor-product surfaces with clamped or unclamped ends. See
[the porting inventory and batch plan](docs/porting/README.md) and
[the geometry model](docs/geometry-model.md).

[Planar B-rep primitives](docs/porting/planar-brep.md) construct exact rectangular
and circular sheets with oriented topology and parameter-space trims.
[Solid boxes](docs/porting/solid-boxes.md) construct closed rectangular solids,
annular sectors, and full hollow cylinders with shared B-rep edges.
[Uniform rounded boxes](docs/porting/rounded-boxes.md) combine planar sides,
cylindrical edge rounds, and spherical vertices in one closed solid.
[Selected box rounds](docs/porting/selected-box-rounds.md) round selected
edges of an existing rectangular solid with planar clips, elliptic mitres,
and spherical corners. Disconnected groups can use different radii.
[Linear-radius rounds](docs/porting/linear-radius-rounds.md) construct the
exact rolling-ball envelope between planes and clip one edge of a rectangular
solid. A taper to radius zero closes at the original vertex.
[Linear-radius perimeter junctions](docs/porting/variable-edge-junctions.md)
connect adjacent rounds at their law-radius rail stations around a convex
polygonal cap, including solids with inclined side faces.
They also join a straight-edge linear-radius round to a box's existing
quarter-cylinder round.
[Spline radius laws](docs/porting/cubic-radius-rounds.md) fit the straight-edge
ball envelope across nonuniform B-spline spans and clip it to the end planes
of a rectangular solid. Polynomial and rational laws preserve exact planar
contact rails. Polynomial and rational tapers can close at one or both original
vertices of a planar solid.
[Radius law corners](docs/porting/radius-law-corners.md) build spherical dip
zones and shared peak intersections where adjoining spline pieces have
different slopes. A rounded box edge can also taper to zero on either side of
an interior peak.
[Exact round removal](docs/porting/fillet-removal.md) restores the shared sharp
edge of a four-sided fillet with planar neighbors or a ring fillet on
coaxial analytic supports or a plane and a spline extrusion.
[Mixed corners](docs/porting/rolling-ball-spines.md#mixed-chamfer-insertion-into-a-closed-solid)
join a convex straight chamfer to a concave circular chamfer and trim both to
planar caps in the input solid.
[Bounded surface intersections](docs/porting/surface-sections.md) clip
sphere-plane, sphere-sphere, sphere-cylinder, sphere-cone, sphere-torus,
cylinder-plane, cone-plane, torus-plane, spline-plane, and plane-plane
sections to both charts. They also cover bounded cylinder pairs,
cylinder-cone pairs, cone pairs, torus-cylinder and torus-cone
sections, torus pairs in general placements, and bounded spline pairs.
The results include corresponding parameters and lift error information.
Extrusion-plane sections preserve exact cap splines and clip their
coincident regions to the plane window. A folded coincident band returns
its outer boundary when the sweep covers the clipped window across the band.
`Brep.Boolean` and `BrepOperations.Boolean` compute union, intersection, and
difference for closed manifold solids with separate or transverse boundaries.
They return closed B-reps with material and cavity regions. Empty results have
an exterior region and can pass through Record and Convert. See the
[verified Boolean cases](docs/porting/solidcore.md).
[Conic solids](docs/porting/conic-solids.md) construct capped cylinders, cones,
and frustums, including exact UV boundaries at cone apexes.
[Toroidal bodies](docs/porting/torus.md) provide exact doubly periodic surfaces
and B-rep topology for ring, horn, and spindle tori.
[Spherical solids](docs/porting/sphere-solids.md) construct the one-face sphere
with singular pole trims and the four-face sphere with nonsingular charts.
[Spherical ball corners](docs/porting/ball-corners.md) construct an exact
open shell from contact directions or solve it from planar and supported
mixed plane–quadric configurations.
[Angular primitives](docs/porting/angular-primitives.md) construct capped
spherical, conic, cylindrical, and toroidal sectors, plus cones with tilted
elliptic ends.
[Profile sweeps](docs/porting/profile-sweeps.md) translate and revolve supplied
spline profiles, with repeated bands, end caps, and shared B-rep topology.
[Boundary blends](docs/porting/surface-guided-loft.md#blends-between-face-boundaries)
construct ruled or derivative-controlled transitions between selected face edges.
[Draft sweeps](docs/porting/draft-sweep.md) build ruled walls between a spline
profile and its offset, with mitered or rounded corners and selectable end caps.
[Planar path sweeps](docs/porting/planar-path-sweep.md) carry a profile along a
planar path with sharp straight-span joints, optional caps, and nested regions
on closed paths.
[Pipe sweeps](docs/porting/pipe-sweep.md) carry a circular section along a spline
centerline with rotating or fixed section orientation and optional end disks.
[Curve sweeps](docs/porting/curve-sweep.md) carry arbitrary spline profiles or
selected B-rep boundaries with placement, scaling, and cap options.
[Non-manifold linear sweeps](docs/porting/non-manifold-linear-sweep.md) translate
selected faces, edges, or vertices of a B-rep, with shared interfaces, sheets,
and wire edges.
[Non-manifold rotational sweeps](docs/porting/non-manifold-rotational-sweep.md)
revolve B-rep selections, including axis contacts, circular wires, and full turns.
[B-rep boundary stitching](docs/porting/brep-boundary-stitching.md) joins
sheet boundaries into oriented shells and closed material regions.
[Whole-body stitching and orientation](docs/porting/brep-whole-body-stitching.md)
repairs eligible boundaries in two tolerance passes and orients surface charts.
The orientation query can also work directly on unsewn trimmed faces.
[Selected-face stitching](docs/porting/brep-selected-face-stitching.md) imprints
planar face intersections, merges coplanar overlap cells, and joins eligible rims.
[Advanced B-rep stitching](docs/porting/advanced-brep-stitching.md) exposes
short-edge cleanup, vertex splitting, manifold restrictions, and sliver removal.
[B-rep face-pair stitching](docs/porting/brep-face-pair-stitching.md) checks
selected boundaries, joins eligible lamina vertices, and can remove matched faces.
[B-rep normal orientation](docs/porting/brep-normal-orientation.md) propagates
the orientation of a seed face along sewn edges and nearby unsewn boundaries.

The [parameter interval](docs/porting/parameter-interval.md) covers one-dimensional bounds and interval operations. The [periodic interval](docs/porting/periodic-interval.md)
adds a directed domain with a seam and supports unions, intersections, and differences. The
[coordinate frame](docs/porting/coordinate-frame.md) covers right-handed placement,
local and world mappings, reflection, rotations, and matrix exchange. The
[general transform](docs/porting/general-transform.md) also handles nonuniform
scaling, nonorthogonal bases, singular plane projections, and transformed bounds.
[Two-dimensional bounds](docs/porting/bounds-2d.md) provide rectangular parameter
domains, including classification, periodic intersections, and line clipping.
[Three-dimensional bounds](docs/porting/bounds-3d.md) provide axis-aligned
boxes, line intersections, and spatial queries. [Pseudoboxes](docs/porting/pseudobox-3d.md)
extend spatial bounds to rotated, skew, and left-handed bases, with geometric
projection and axis-aligned circumscription.
[Polynomial roots](docs/porting/polynomial-roots.md) covers quadratic, cubic, and
quartic equations. [Dense matrix operations](docs/porting/dense-matrix.md) include
LU and singular value factorizations, linear and least-squares solves, and
symmetric eigensystems. [Gauss–Legendre quadrature](docs/porting/gauss-legendre.md)
provides integration rules up to 40 nodes.
[Numerical integration](docs/porting/numerical-integration.md) covers adaptive
scalar integration, ODE stepping, and polynomial interpolation and extrapolation.
[Scalar local solving](docs/porting/local-solver-1d.md) provides bracketed
root and extremum searches and bounded or periodic Newton iteration.
[Multidimensional local solving](docs/porting/local-solver-nd.md) provides
Newton iteration over parameter domains and finite-difference Jacobians.
[Spatial trees](docs/porting/spatial-tree.md) provide ordered bounding-box
hierarchies and an index for geometric queries. [Surface subdivision](docs/porting/surface-subdivision.md)
adds UV neighbors and trim-state propagation.
[Surface point drops](docs/porting/surface-point-drops.md) find nearest,
normal, and tolerance-qualified points on bounded spline surfaces, with
UV parameters and spatial witnesses.
[Global surface-point queries](docs/porting/surface-point-queries.md)
also find farthest points and return distinct normal and contact
components with optional distance bounds.
[Directional surface maxima](docs/porting/surface-directional-maxima.md)
find signed support values and original-surface witnesses over a
bounded UV rectangle.
[Tight surface bounds](docs/porting/surface-tight-bounds.md) enclose
the clipped spline in the world axes, including interior supports.
[Control-net bounds](docs/porting/surface-control-net-bounds.md) enclose all
spline-surface controls in the world axes or a selected basis, with optional padding.
[Partial control-net statistics](docs/porting/surface-control-net-statistics.md)
report the supporting corners, boxes, chord heights, and turning angles over a UV rectangle.
[Full control-net variation](docs/porting/surface-control-net-variation.md) adds
diagonal chord heights to capture twists between straight rows and columns.
[Sampled surface variation](docs/porting/surface-sampled-variation.md) estimates
chord heights and turning from evaluated positions over a UV rectangle.
[Surface normal bounds](docs/porting/surface-normal-direction-bounds.md) estimate
the angular range of oriented normals from samples and control-net edges.
[Spline isocurves](docs/porting/surface-isocurves.md) extract an exact
polynomial or rational section at a fixed U or V, with optional clipping.
[Surface parameterization](docs/porting/surface-parameterization.md) maps UV
domains affinely, swaps the axes, and reverses either axis while preserving
the surface geometry.
[STEP surface derivatives](docs/porting/step-surface-derivatives.md) evaluate
cylinders, cones, spheres, tori, and spline revolutions through third order
and convert between their STEP and rational spline coordinates on full and
partial sweeps.
[STEP surface point queries](docs/porting/step-surface-point-queries.md) find
distance extrema, normal points, and contacts in the original STEP rectangle.
[Surface extraction and splitting](docs/porting/surface-clipping.md) produce
rectangular patches and shared-edge pieces in the original UV coordinates.
[Surface knot insertion](docs/porting/surface-knot-insertion.md) refines either
parameter axis from an explicit list, a knot count, or sampled isocurve distance.
[Surface knot removal](docs/porting/surface-knot-removal.md) simplifies either
axis within a shared model-space tolerance and preserves protected knots.
[Surface degree elevation](docs/porting/surface-degree-elevation.md) raises
either degree while preserving the original parameterized surface.
[Surface degree reduction](docs/porting/surface-degree-reduction.md) lowers
the degree on selected axes within a shared model-space tolerance.
[Surface measures](docs/porting/surface-measures.md) report control-polygon
lengths, midpoint chord sizes, and sampled first-partial lengths.
[Mixed surface derivatives](docs/porting/surface-derivatives.md) evaluate
rectangular or total-order partials with independent U and V knot sides.
[Cross-boundary derivative curves](docs/porting/surface-boundary-derivative.md)
represent the first partial along any of the four sides as a spline.
[Surface boundary replacement](docs/porting/surface-boundary-replacement.md)
replaces an edge and tapers the change over a chosen band.
[Surface grid fitting](docs/porting/surface-grid-fitting.md) interpolates or
approximates rectangular point samples with a tensor-product spline.
[Bicubic grid interpolation](docs/porting/surface-bicubic-interpolation.md)
estimates Akima or Bessel tangents from samples and supports prescribed tangent planes.
[Grid interpolation with boundary tangents](docs/porting/surface-tangent-fitting.md)
supports explicit UV sites, closure tangents, and prescribed first partials.
[Grid interpolation with prescribed edges](docs/porting/surface-boundary-interpolation.md)
fits samples within four polynomial boundary curves on compatible bases.
[Toleranced grid fitting](docs/porting/surface-grid-tolerance.md) reduces
the control net of a rectangular sample grid within a model-space error budget.
[Scattered point fitting](docs/porting/surface-scattered-fitting.md) assigns
UV coordinates by plane projection and fits a clamped surface with a fixed-size control net.
[Polynomial approximation of rational surfaces](docs/porting/surface-polynomial-approximation.md)
fits a bicubic spline over the original UV rectangle.
[Curves on surfaces](docs/porting/curve-on-surface.md) evaluate a UV spline
on its source patch with one-sided derivatives through third order, surface
partials, normals, tangent rates, continuity at break parameters, spatial spline
approximation, approximate bounds, point drops, and normal and lateral gap
estimates. They support extraction,
reversal, affine reparameterization, spatial transforms, reflections, and
parallel and perspective plane projection. Endpoint edits can retain the
surface constraint or produce a deformed spatial spline.
[Surface-normal crossings](docs/porting/surface-projected-crossings.md) find
pairs whose displacement is perpendicular to the supporting surface.
[Curve drops onto spline surfaces](docs/porting/surface-curve-drops.md) trace
regular normal projections over a whole source interval or return the
pieces inside a bounded UV rectangle. Traces along a closed seam can
retain both UV representations. The `AllClosest` overloads trace
equivalent closest starting branches. Given a starting UV point, the seeded
isocurve operation can return a straight UV trace in the source
parameterization.
[Curve lifting](docs/porting/surface-curve-lifting.md) traces a UV spline on
a spline or STEP surface and builds a spatial spline with one-sided derivatives at creases.
`BrepPrimitives.CreateTrimmedSurfaceSheet` builds a sheet from ordered spatial
loops on a spline surface. It certifies the recovered UV trims and divides
periodic seam crossings into patches with shared edges. An uncut hole stays
in its containing patch. See the [SolidCore port ledger](docs/porting/solidcore.md)
for the covered cases.
[Four-boundary subsurface fitting](docs/porting/surface-subsurface.md) fits
a spline patch inside four supplied edges and can return a map back to the source UV domain.
[Interpolating lofts](docs/porting/surface-loft.md) build polynomial or rational
spline surfaces through ordered cross sections with optional first-derivative seam matching.
[Approximate lofts](docs/porting/surface-approximate-loft.md) fit ordered
sections within a model-space tolerance or with a fixed longitudinal control count.
[Spine lofts](docs/porting/surface-spine-loft.md) place sections in transported
frames and interpolate with optional spine-based derivative constraints.
[Guided lofts](docs/porting/surface-guided-loft.md) interpolate ordered
sections with optional exact boundary rails, C1 or G1 end conditions,
and rail-aware knot simplification.
[Bilinear Coons patches](docs/porting/surface-coons-patch.md) fill a
four-sided boundary of B-spline or NURBS curves with a spline surface.
[Coons patches with transverse derivatives](docs/porting/surface-coons-derivatives.md)
add first-partial fields along four polynomial boundary curves.
[Cross-boundary derivative strips](docs/porting/surface-derivative-strip.md)
construct a linear strip from a boundary and a constant or varying transverse field.
[Cross-boundary fields from endpoint data](docs/porting/curve-cross-boundary-field.md)
build the transverse vector field from a spline boundary and its endpoint frames.
[Cross-boundary field fitting](docs/porting/curve-cross-boundary-approximation.md)
sets the endpoint rates of an existing polynomial field using angularly controlled refinement.
[N-sided patch fans](docs/porting/surface-n-sided-patch.md) fill polynomial
spline loops with Coons patches that meet along radial seams.
[Supported corner fans](docs/porting/surface-coons-derivatives.md#supported-corner-fans)
can keep the original rim curves and close prepared openings in a B-rep shell.
[Fitted cross-boundary derivative fields](docs/porting/surface-boundary-field-fit.md)
interpolate the transverse partial of a surface with optional endpoint vectors and twists.
[Point-cloud surface shaping](docs/porting/surface-cloud-shaping.md) deforms
a spline interior while preserving selected boundary derivative orders.
[Derivative-constrained shaping](docs/porting/surface-derivative-shaping.md)
reuses a prepared solve to displace surface positions and mixed partials.
[Boundary-constrained point-cloud fitting](docs/porting/surface-boundary-cloud-fit.md)
constructs the starting patch from four boundary curves and optional transverse partials.
[Surface parameter extension](docs/porting/surface-parameter-extension.md)
continues or appends boundary spans and supports point and derivative evaluation outside the original domain.
[Surface distance extension](docs/porting/surface-distance-extension.md)
estimates exterior parameters from cross-section lengths and extends selected edges.
[Gordon surfaces](docs/porting/surface-gordon.md) blend two intersecting
families of spline curves into a polynomial surface.
[Swung surfaces and translational sweeps](docs/porting/surface-tensor-sweeps.md)
combine a spline profile and trajectory on their original parameter domains.
Swung sheet construction normalizes a set of trajectory and profile pairs
and builds B-rep faces with periodic seams.
[Planar profile offsets](docs/porting/composite-offsets.md#closed-planar-profiles)
build inset, expanded, and annular sheets from closed contours.
[Oriented sweeps](docs/porting/surface-oriented-sweep.md) carry a spline
section along a trajectory using transported frames and optional axis scales.
They can retain the trajectory as an exact surface isocurve.
[Multi-profile sweeps](docs/porting/surface-profile-sweep.md) align and blend
an intersecting network of ordered profiles and rails in local frames.
[Sample-based knot removal](docs/porting/surface-sample-knot-removal.md)
simplifies polynomial and rational surfaces using a prescribed parameter grid.
[Surface offsets](docs/porting/surface-offset.md) translate planar patches,
offset profiles of revolutions and perpendicular extrusions, or fit signed
normal displacements on free-form spline surfaces.
[Geodesic curve offsets](docs/porting/curve-geodesic-offset.md) follow a
surface for a fixed arc length to either side of a guide.
[Spline-surface normals](docs/porting/surface-normals.md) provide oriented
normals, local limiting directions, and averaged pole normals.
[Surface curvature](docs/porting/surface-curvature.md) gives the fundamental
forms, signed principal curvatures and directions, and normal sections.
[Local surface shape](docs/porting/surface-shape.md) classifies isoparametric
bending, compares second-order shape, and projects vectors into the UV tangent basis.
[Spline-surface knot continuity](docs/porting/surface-continuity.md) reports
knot multiplicities, measured continuity, crease knots, and continuous UV rectangles.
[Spline-surface poles](docs/porting/surface-singularities.md) classify exact
and approximate pole sides and the singular directions at a parameter.
[Spline-surface seams](docs/porting/surface-seams.md) check closure,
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
[Coons patch construction](docs/porting/surface-coons-derivatives.md)
[Spline-surface degeneracy](docs/porting/surface-degeneracy.md) classifies point-sized
and curve-like patches and locates flat corners with parallel tangents.
[Spline-surface planarity](docs/porting/surface-planarity.md) reports a candidate plane
and control-net deviation, and checks local flatness from principal curvatures.
[Directional enclosures](docs/porting/polar-box.md) bound directions on the unit sphere and
support angular projection, enclosure combinations, and separation queries.
[Global solver traversal](docs/porting/global-solver.md) prunes spatial branches and passes
surviving node tuples to local solvers.
[Solver solutions](docs/porting/solver-solutions.md) store endpoints and object parameters,
and support ordered accumulation of point and range results.
[Line, segment, and plane queries](docs/porting/line-geometry.md) compute closest points,
intersections, and geometric projections.
[Triangle and planar geometry](docs/porting/planar-geometry.md) adds triangle distance,
signed polygon area, plane bounds, and skew-basis coordinates.
[Point-set fitting](docs/porting/point-set-fitting.md) provides centroids,
least-squares lines and planes, and residual-based classification.
[Plane intersections and spheres](docs/porting/plane-sphere.md) provide
two- and three-plane intersection, four-point sphere construction, and
minimum enclosing spheres with boundary support indices.
[Circles and circular arcs](docs/porting/circle-arc.md) support three-point and
tangent-based construction, rational quadratic controls, and nearest and
farthest point queries.
[Circular B-splines](docs/porting/curve-circular-factory.md) represent full circles
and directed arcs as clamped rational curves of degree two, four, or five.
[Line and plane intersections](docs/porting/radial-intersections.md) cover
lines with spheres and projected conics, and planes with circles.
[Circle-pair intersections](docs/porting/circle-pairs.md) cover projected
coplanar circles and circular sections on the same sphere.
[Circle analysis and fitting](docs/porting/circle-analysis.md) provides
geometric silhouette points, sampled circle gap estimates, and tangent arc
fitting.
[Curve differential geometry](docs/porting/curve-differential.md) computes
signed curvature, Frenet frames, and parametric and geometric continuity
from supplied derivatives.
[Surface and volume directional derivatives](docs/porting/directional-derivatives.md)
evaluate the chain rule through third order and surface Hessians in two
parameter directions.
[Geometric predicates](docs/porting/geometric-predicates.md) classify local
curve contact, four-point bends, and perpendicular separation of direction cones.
[Spline knot utilities](docs/porting/spline-knots.md) distribute new knots
inside a parameter interval and compute Greville abscissae for curves and surfaces.
[Curve knot insertion](docs/porting/curve-refinement.md) refines polynomial and
rational B-splines while preserving the curve at the same parameters.
[Knot spacing refinement](docs/porting/curve-knot-spacing.md) bounds the ratio
of neighboring active span widths by inserting midpoints.
[Curve knot removal](docs/porting/curve-knot-removal.md) removes copies of a
chosen knot within a local deviation tolerance.
[Multi-knot simplification](docs/porting/curve-knot-simplification.md) removes
interior knots within a total deviation tolerance and can preserve endpoint derivatives.
[Refitting after knot removal](docs/porting/curve-refitting.md) improves the
fit to source samples while retaining the reduced spline's endpoint constraints.
[Point-set refitting](docs/porting/curve-point-refit.md) moves spline controls
toward a set of target points, supports fixed positions and endpoint constraints,
and returns the closest distance for each target.
[Local point interpolation](docs/porting/curve-force-point.md) moves the
supported controls to pass through one point at a fixed or projected parameter.
[Curve endpoint deformation](docs/porting/curve-endpoint-deformation.md)
moves either end of a bounded curve and preserves or directs its tangent.
[Ordered point approximation](docs/porting/curve-point-approximation.md)
constructs a polynomial spline with endpoint or seam constraints and an optional
maximum point distance.
[Curve reversal](docs/porting/curve-reverse.md) reverses the control net and
parameterization and maps the active domain.
[Curve splitting](docs/porting/curve-split.md) creates two pieces in the
original parameterization and supports full-multiplicity breaks.
[Curve extension and arc length](docs/porting/curve-extension.md) continue an
endpoint span by parameter or distance and measure length over spline intervals.
[Tangent and reflected extension](docs/porting/curve-geometric-extension.md)
add G1 and G2 join constructions to the same extension APIs.
[Curve extraction and parameter mapping](docs/porting/curve-parameterization.md)
select a subcurve and move its active domain while preserving its shape.
[Curve degree elevation](docs/porting/curve-elevation.md) raises the degree
while preserving the parameterized curve and its interior continuity.
[Curve degree reduction](docs/porting/curve-degree-reduction.md) lowers the
degree by one or as far as a supplied model-space tolerance permits.
[Curve compatibility](docs/porting/curve-compatibility.md) gives a set of
B-spline curves a common degree, domain, knot vector, and rational form.
[Cubic construction and open interpolation](docs/porting/curve-interpolation.md)
create curves from control polygons or fit curves through sample points,
with optional endpoint derivatives.
[Hermite interpolation](docs/porting/curve-hermite.md) fits a quadratic or
cubic spline to positions and first derivatives or tangent directions at
every sample, with explicit knot and rational weight options.
[Local C¹ cubic interpolation](docs/porting/curve-c1-interpolation.md)
estimates Akima tangents from ordered points and interpolates them with a
polynomial cubic B-spline.
[Circular arc interpolation](docs/porting/curve-arc-interpolation.md)
passes through ordered points with tangent-continuous circular arcs and
straight spans in a quadratic NURBS.
[Endpoint interpolation](docs/porting/curve-endpoint-interpolation.md)
constrains either end of an open spline and selects usable interior knots
from a suggested basis.
[Closed interpolation and higher curve derivatives](docs/porting/curve-closed-interpolation.md)
match the specified derivative orders across a closed seam and evaluate
one-sided derivatives of polynomial and rational splines.
[Homogeneous curve control nets](docs/porting/curve-homogeneous.md) support
zero and signed weights, one-sided derivatives, and explicit projection failure.
[Spline projection onto a plane](docs/porting/curve-plane-projection.md)
supports normal, oblique, and perspective projections with the original
degree and parameterization.
[Spatial curve approximation](docs/porting/curve-approximation.md) fits
piecewise cubic splines at requested parameters and reports sampled deviation.
[Polynomial approximation of rational curves](docs/porting/curve-polynomial-approximation.md)
fits a cubic on the original domain with a whole-curve positional error bound.
[Cubic Hermite curves](docs/porting/hermite-curve.md) provide exact endpoint
derivatives, Bézier conversion, coordinate bounds, and planar offset fitting.
[Composite curves](docs/porting/composite-curve.md) retain ordered segments,
traversal directions, parameter intervals, and one-sided joint evaluations.
[Composite approximation and enclosures](docs/porting/composite-segments.md)
fit oriented segments and bound selected portions of a chain.
[Composite assembly](docs/porting/composite-assembly.md) orders unordered
splines into open chains and closed loops with optional straight gap bridges.
[Directional curve offsets](docs/porting/offset-curve.md) evaluate signed
offsets, one-sided derivatives, and reversed or clipped traversals.
[Simple spline offsets](docs/porting/simple-offset.md) infer or accept a
reference normal and fit the full signed offset in the original domain.
[Composite offsets](docs/porting/composite-offsets.md) retain source
parameters and add linear extensions, fillets, or chamfers. Trimmed
offsets split intersections and open-end folds, then retain the pieces
outside the forbidden zone with their original geometry and provenance.
[Single-spline offsets](docs/porting/composite-offsets.md#single-spline-offsets)
can close the ends of an open two-sided offset with exact semicircles.
[Bounded spline-pair intersections](docs/porting/curve-pair-intersections.md)
return isolated crossings and tangencies with their parameter pairs,
residuals, and sides. Straight and curved coincidence return paired
interval endpoints in the original spline parameterizations. The same result
type also represents ordered self-intersections within one spline domain.
[Curve list deduplication](docs/porting/curve-deduplication.md) preserves
the first survivor for each sampled match after intersection.
[Directed curve gaps](docs/porting/curve-gap.md) estimate the largest
closest-point separation over bounded intervals. The result includes both
evaluation witnesses, traversal order, and optional early-exit status.
[Directed curve-to-surface gaps](docs/porting/curve-surface-gap.md) measure
the largest sampled distance to a bounded spline surface and return the
curve parameter, surface UV, and both spatial witnesses.
[Curve and surface intersections](docs/porting/curve-surface-intersections.md)
return isolated contacts and overlap intervals with curve and surface parameters.
[Curve and B-rep intersections](docs/porting/curve-brep-intersections.md)
clip contacts to trimmed faces and retain the contributing faces for each spatial hit.
[B-rep ray firing](docs/porting/brep-ray.md) returns the first face, edge, or
vertex hit and classifies the region on the origin side of that contact.
[B-rep ray and point intersections](docs/porting/brep-ray-intersection.md)
return incident face UV coordinates, world positions, and outward normals.
[B-rep closest points](docs/porting/brep-closest-point.md) project to
vertices, edges, and trimmed faces and retain tied topology witnesses.
`BrepOperations.Meets` and `MeetsEach` test material contact and boundary
proximity on portable records. `GetBoundaryDistance` returns a certified
distance bracket with both witness points.
`BrepOperations.Gather` assembles records while keeping their topology
separate. `Stitch` and `Sew` join matching boundaries and report whether
they enclose a manifold solid. `GetOpenEdges` returns the edge IDs with
one face occurrence in record order.
`BrepOperations.MergeFaces` removes redundant face boundaries on supported
charts, with an option to retain selected input edges.
[B-rep point classification](docs/porting/brep-point-classification.md)
resolves a boundary witness, material region, cavity, or exterior.
[Trimmed-face point queries](docs/porting/face-point-queries.md) classify UV
coordinates, find an interior sample, and project to a single face and its boundary.
[Single-edge queries](docs/porting/edge-point-queries.md) expose the original
trimmed parameter interval, classify parameters, project points, and evaluate unit tangents.
[Edge bounds and length](docs/porting/brep-edge-metrics.md) compute model-space
boxes and measure arc length along the edge's trimmed interval.
[Face and body bounds](docs/porting/brep-bounds.md) enclose trimmed faces,
standalone wires and vertices, and complete B-rep snapshots.
[B-rep material census](docs/porting/brep-material-census.md) counts distinct
material regions and enclosed voids, including solids nested inside cavities.
[B-rep copying](docs/porting/brep-copy.md) creates an independent topology
snapshot with the same geometry, entity IDs, and attributes.
[B-rep transformations](docs/porting/brep-transforms.md) place, rotate,
translate, and scale geometry while retaining topology IDs and UV trims.
[Trimmed-face area and centroid](docs/porting/brep-face-measures.md)
integrate the area and spatial first moments inside a face's trim loops.
[Body surface area and volume](docs/porting/brep-body-measures.md) measure
faces and enclosed material, including bodies with shared interfaces and voids.
[Mass properties](docs/porting/brep-mass-properties.md) compute the uniform-density
mass, centroid, inertia moments, and inertia products of a manifold solid.
[Entity mass attributes](docs/porting/brep-mass-attributes.md) add effective volume
for sheets with thickness, wire edges with cross-sections, and isolated vertices.
[Coincident section trimming](docs/porting/coincident-sections.md) retains
one spline interval in its original parameterization after detecting retraces.
[Projected curve-pair minima](docs/porting/projected-curve-pairs.md) find
closest pairs in a projection plane while returning the original spatial
points. Clipped domains and equal-distance parameter ranges are supported.
[Projected curve-pair maxima](docs/porting/projected-curve-maxima.md) find
farthest pairs on clipped domains, with a distance band, optional lower
bound, and ranges for supported equal-distance configurations.
[Spatial curve-pair extrema](docs/porting/spatial-curve-extrema.md) find
closest and farthest pairs in three dimensions, including skew segments,
clipped endpoints, and equal-distance ranges for supported configurations.
[Spatial common normals](docs/porting/spatial-curve-normals.md) find pairs
whose connecting displacement is perpendicular to both spline tangents,
including distance saddles and continuous correspondences.
[Spatial fixed-distance pairs](docs/porting/spatial-curve-at-distance.md)
find curve pairs at a specified three-dimensional distance with a connector
normal to the second spline. Supported continuous results include parallel
segments, coaxial arcs, and spherical or cylindrical receivers.
[Signed pivot minima](docs/porting/signed-pivot-curve-pairs.md) minimize
signed rotation between equal-radius projected witnesses around a pivot,
with a closed half-plane constraint on the second spline.
[Signed connector angle minima](docs/porting/signed-angle-curve-pairs.md)
choose bounded endpoint, corner, and tangent contacts by the signed
direction of their projected connector.
[Spatial signed directed minima](docs/porting/spatial-signed-curve-pairs.md)
find curve pairs aligned along a spatial direction and compare their
signed longitudinal separation, including continuous projected matches.
[Orthogonal projected intersections](docs/porting/projected-curve-intersections.md)
find spline pair and self-intersections, with original spatial witnesses for
isolated contacts, shared traces, and spans that project to a point.
[Rotated-plane intersections](docs/porting/rotated-curve-intersections.md)
use a rotation axis and perpendicular in-plane direction to specify the
projection plane for the same point and range queries.
[Perspective projected intersections](docs/porting/perspective-curve-intersections.md)
preserve source parameters through perspective projection and return point and
range contacts on finite projected spline intervals.
[Projected bitangents](docs/porting/projected-bitangents.md) find common
tangent lines with spatial witnesses, one-sided contacts, and straight contact spans.
[Directed curve-pair minima](docs/porting/directed-curve-minima.md) find
the shortest projected connectors parallel to a specified direction.
Results include clipped witnesses and continuous equal-distance ranges.
[Directed curve-pair maxima](docs/porting/directed-curve-maxima.md) find the
longest aligned projected connectors, with a distance band and optional lower bound.
[Signed directed curve-pair minima](docs/porting/signed-directed-curve-minima.md)
rank aligned connectors by signed longitudinal separation and accept negative upper bounds.
[Homogeneous curve editing](docs/porting/curve-homogeneous-editing.md) refines,
splits, and reverses raw weighted controls, including those at projection poles.
[Homogeneous extraction and elevation](docs/porting/curve-homogeneous-ranges.md)
clamps subintervals and raises the spline degree in weighted coordinates.
[Homogeneous knot removal and degree reduction](docs/porting/curve-homogeneous-reduction.md)
simplify signed and zero-weight control nets within a model-space deviation budget.
[Homogeneous multi-knot simplification](docs/porting/curve-homogeneous-simplification.md)
removes eligible knot copies while preserving selected endpoint derivatives.
[Homogeneous arc length](docs/porting/curve-homogeneous-length.md) measures full
or partial spans with signed weights and reports undefined projection intervals.
[Sampled curve length](docs/porting/curve-sampled-length.md) sums chords on a
uniform parameter grid for spatial curves.
[Distance-based knot insertion](docs/porting/curve-distance-insertion.md)
refines Cartesian and homogeneous curves using per-span chord estimates.
[Signed arc-length travel](docs/porting/curve-arc-travel.md) finds the parameter
reached from an arbitrary start and reports travel past the active domain.
[Arc-length reparameterization](docs/porting/curve-arc-parameterization.md)
maps each spline section to its measured length while preserving its control net.
[Chord-length sampling](docs/porting/curve-chord-sampling.md) returns ordered
point and parameter pairs with their measured spacing error.
[Arc-length rebuilding](docs/porting/curve-arc-length-rebuild.md) uses those
samples to fit a cubic spline with endpoint derivative constraints and an
optional sampled deviation measurement.
[Curve continuity evaluation](docs/porting/curve-continuity.md) compares
the two sides of knots, joins, and closed seams across spline and analytic curves.
[Checked line and ellipse factories](docs/porting/line-ellipse-factories.md)
construct unbounded lines, line segments, and full ellipses. Segments and
ellipses can also produce B-spline control nets.
[Planar outlines](docs/porting/planar-outlines.md) construct rectangles and
regular polygons as ordered, closed sequences of line segments.
[Elliptical arcs](docs/porting/elliptical-arcs.md) cover parameter angles
and polar rays, with signed sweeps and rational spline conversion.
[Helix fitting](docs/porting/helix-fit.md) constructs cubic approximations
of cylindrical and conical helices with validated input and fit tolerance.
[Curve loop ordering](docs/porting/curve-loops.md) groups spline curves into
closed traversals and returns their orientations, common plane, and bounds.
[Curve tessellation](docs/porting/curve-tessellation.md) produces parameterized
polylines using chord height, tangent angle, and segment length criteria.
[Planar region grouping](docs/porting/planar-regions.md) classifies closed
curve loops as outer boundaries, holes, and islands and orients their traversals.
[Line and arc fitting](docs/porting/line-arc-fit.md) approximates a spline with
oriented line segments and circular arcs and records the associated source intervals.
[Parabolas and hyperbolas](docs/porting/open-conics.md) provide STEP
parameter evaluation, inversion, reversal, and exact quadratic spline conversion.
[Analytic point queries](docs/porting/analytic-point-queries.md) find nearest,
farthest, normal, and tolerance-qualified points on lines, circles, and conics.
[B-spline point queries](docs/porting/spline-point-queries.md) add prescribed
distance, one-sided knot solutions, and equidistant intervals to the same API.
[Projected point queries](docs/porting/projected-point-queries.md) evaluate
B-spline distance extrema in a plane and return the original spatial points.
[Projected tangent queries](docs/porting/projected-tangents.md) find B-spline
tangent lines through a target after orthogonal projection.
[Planar directed point queries](docs/porting/directed-point-queries.md) find
unsigned and signed distance extrema along the projected line through a target.
[Spatial directed point queries](docs/porting/spatial-directed-points.md) rank
approaches to a 3D line by signed distance and find forward ray hits.
[Local point queries](docs/porting/local-point-queries.md) use a starting parameter
to find a nearby distance extremum, normal, intersection, prescribed-distance point,
or spatial line or ray approach.
[Point drops](docs/porting/curve-point-drops.md) combine a seeded local search,
a global fallback, and optional snapping to a curve endpoint.
[Curve-plane queries](docs/porting/curve-plane-queries.md) find isolated contacts
and coplanar intervals, classify the source domain, and trim the positive pieces.
[Curve joining](docs/porting/curve-joining.md) assembles oriented spline
segments and joins straight line intervals while preserving their analytic parameterization.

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

## Build and test

From this directory with a .NET SDK that supports .NET 10:

```sh
dotnet build TedToolkit.Geometry.slnx -c Release
dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release --no-build
```

TUnit checks analytic invariants, migrated SolidCore regressions, and
checked-in reference observations.

## Regenerate historical SolidCore reference observations

Initialize SolidCraft and install the Rust toolchain specified in
[solidcore-pin.json](solidcore-pin.json). The following PowerShell example prepares
the historical source cache, regenerates the hollow-cylinder observation,
and uses it in a Release test run.

```powershell
git submodule update --init -- externals/solidcraft
python build/solidcore_source.py --prepare-legacy
$pin = Get-Content solidcore-pin.json -Raw | ConvertFrom-Json
rustup toolchain install $pin.rustToolchain --profile minimal
python tests/Reference/capture_solidcore.py --fixture hollow-cylinder --output .reference/hollow_cylinder.solidcore.json
$env:TEDTOOLKIT_HOLLOW_CYLINDER_SOLIDCORE_REFERENCE = (Resolve-Path .reference/hollow_cylinder.solidcore.json).Path
dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release --no-build
Remove-Item Env:TEDTOOLKIT_HOLLOW_CYLINDER_SOLIDCORE_REFERENCE
```

The [port ledger](docs/porting/solidcore.md) links upstream symbols and managed
regressions, including fixture-specific tolerances and behavior differences.

## Upstream references

[SolidCraft](externals/solidcraft) is the Git submodule under `externals/`.
Its vendored `solidcore/` tree supplies Geometry's source inventory and test
assets. The legacy live comparison job prepares its own pinned historical
source under `.reference/`. See the [pin transition](docs/porting/README.md#solidcore-pin-transition)
for the remaining work on current live comparisons. Geometry uses its own
NuGet version to describe the managed API and its release maturity.

## License

[Apache-2.0](LICENSE). See [NOTICE](NOTICE) for source and test attribution.
