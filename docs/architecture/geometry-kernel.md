# Geometry kernel architecture

The pinned SolidCore revision defines the algorithm scope, module boundaries,
and differential test baseline. Each port implements the behavior in managed
code and records material differences from SolidCore.

Managed APIs follow C# conventions for naming, value types, immutable
snapshots, ownership, and failures. Rust implementation shapes can be
adapted while retaining the geometry contract and its regression evidence.
When the appropriate C# contract is unclear and the alternatives materially
change caller behavior, seek the project owner's decision before fixing the
public API.

| Project | Responsibility | Project dependencies |
| --- | --- | --- |
| `TedToolkit.Geometry` | Kernel evaluation, geometry algorithms, and runtime B-rep | None |
| `TedToolkit.Geometry.Record` | Versioned portable data and structural validation | None |
| `TedToolkit.Geometry.Convert` | Record and kernel conversion, including oriented shell uses | Kernel, Record |
| `TedToolkit.Geometry.Ops` | Model operations and measurements through the record boundary | Kernel, Record, Convert |
| `TedToolkit.Geometry.Tess` | Indexed mesh output with shared boundary samples and entity provenance | Kernel, Record, Convert |

`StepPart21.Parse` reads STEP exchange records without kernel dependencies.
Convert resolves representation units and maps supported STEP entities
to the existing geometry types. The kernel methods retain their original
parameter conventions.

The kernel's `Brep` is an immutable in-process snapshot with typed entity IDs.
A `BrepRecord` stores indices and values in model units. Its shell table can
represent opposite sides of a boundary once, with a directed use in each region.
Record distinguishes the exterior flag from a bounded void. Convert reconstructs
the kernel's region-owned shells and maps the exterior to its native managed
void flag. Edge intervals, UV trims and orientation metadata survive the conversion.
An inner loop can name a vertex in place of UV trims. A shell can carry
oriented face uses, wires, or one isolated vertex. A wire-only shell or
isolated vertex shell belongs to one region. The complete topology mesh
includes supported sheet faces, wire samples, and the mesh index of each
included B-rep vertex.

An edge has one radial occurrence for each incident trim, including
both trims of a seam. A record may supply the radial cycle explicitly.
The primary occurrence follows the region-shell-face walk and the rest
preserve the authored cycle or derive from incident inward directions.
Canonical renumbering is explicit so callers can retain existing IDs
during ordinary record exchange.

Complete topology validation checks that oriented loop endpoints
connect, face sides have valid shell memberships, and each bounded
region has an outer closed shell. A closed shell bordering a bounded
void contributes its cavity wall to surface area and subtracts it from
the oriented material volume. Straight triangular plane charts use
the same shared edge cache as rectangles and planar annuli.
Typed UV trims expose `ICurve2d` and retain their planar control data through
B-rep records. The same trim can be evaluated in the existing spatial
interface at Z = 0 for kernel operations.

An edge's `Curve` supplies the parameter for its modeled interval. A
`CurveLabel` can name the line, circle, or ellipse described by that spline.
Convert verifies circle and ellipse labels over the full spline domain.
The form must stay on the named conic and traverse it anticlockwise by at
most one turn. The spline retains its parameterization through exchange.
For a new edge, `BrepConverter.WithAnalyticEdgeForm` builds the exact form
and returns its modeled interval in the spline's parameter. Conic forms
on the same frame share `ConicSplineForm.ParameterAtAngle`, with four
parameter units per turn. The line form keeps the original line parameter.
A UV curve with a `TrimRecord.ParameterInterval` keeps its authored support
through exchange and uses the specified subinterval for normalized traversal.
Bare circle and ellipse edge intervals may cross the angular seam.
Complete topology validation can require matching active pcurve and edge
limits for callers that share the same parameter units across both curves.

For a named analytic face, `SurfaceLabel` carries its defining data and
`NurbsForm` carries the spline used for UV evaluation. The modeled rectangle
restricts the spline exactly in its original parameters. Record stores both the
original spline and the rectangle, so evaluation can use a bounded patch while
exchange preserves the producer's original net. `SurfaceSplineForm` builds an exact quarter-arc
support from a cylinder, cone, sphere, torus, or placed-revolution label. It also maps between
the analytic and spline charts. For an isoparametric boundary,
`CreateIsoTrimAtU` and `CreateIsoTrimAtV` return a spatial spline and UV
segment on the same parameter interval. `BrepConverter.CreateAnalyticFace`
stores the label, tensor-product form, modeled rectangle and loop indices.

A placed revolution preserves the profile's U/V choice and applies its
affine placement after rotation. For a signed homogeneous profile,
`PlacedRevolutionSurface3d.ToHomogeneousSplineForm` retains the weighted
numerators and weights through tensor-product construction. A face form
has positive degrees, finite Cartesian controls, and positive weights.

`SurfaceChartAlignment.Align` selects sweep and tube phases for analytic
face rectangles before their forms are generated. Circular adjacency
connects coaxial charts. An edge created with the aligned adjacent charts
uses the corresponding quarter grid and carries its original topology
and attributes. The new spline interval is shared by every trim on that edge.

`SurfaceBoundaryExtent.TryMeasure` projects directed spatial loops onto
a surface and recovers the unwrapped rectangle. Free pole coordinates are
excluded from bounds. `SurfaceChartAlignment.TryMeasureChart` supplies
the analytic label and rectangle for chart alignment and form generation.

`MoveSeam` starts a closed spatial spline or polyline at an interior
parameter. It keeps the tail and translates the head by one active interval
length. `BrepConverter.WithClosedSplineEdgeForm` prepares a portable edge
whose unwrapped interval crosses the source seam. The edge retains its
interval and endpoints so incident trims can be authored in that interval.

`SurfaceParameterCurves.TryRecoverExact` recovers a polynomial or rational
UV spline from an existing spatial edge on an analytic or spline support.
Its interval and direction match the spatial curve's own parameters.
Boundary traversal remains a property of the trim use. On closed splines,
the projected chart can cross the seam while keeping its parameter speed.
`BrepConverter.TryRecoverExactParameterCurve` uses the record's modeled
spatial curve and interval and returns a portable UV curve for the face.

`UvCurveIntegration.GetFluxIntervals` partitions a UV spline's active
domain for Gauss integration along a face boundary. The Ops entry point
takes a portable UV curve record. Callers supply the flux integrand and
quadrature rule. Built-in B-rep measurements use adaptive integration
with explicit splits at surface knot crossings.

`SurfaceParameterCurves.TryRecoverLoop` aligns the occurrences of an
ordered boundary across both periodic coordinates. The same spatial seam
can be used twice with distinct UV placements. At a pole the modeled face
rectangle selects the extent, and adjacent UV endpoints can differ along
the collapsed coordinate. Callers can supply the UV spline for any
occurrence, which keeps its original parameterization and weights during
period translation. `BrepConverter.TryRecoverExactParameterLoop` maps
modeled edge indices and traversal directions to a portable loop.

`SurfaceParameterCurves.TryFit` projects and fits an edge that lacks a
closed-form UV curve. It keeps the spatial edge parameters and checks
the distance of the fitted surface lift at sampled parameters. The
modeled rectangle guides preimage selection and bounds the fit on open
or partial chart axes. `TryRecoverFittedLoop` prefers authored and exact
trims, fills missing uses, and applies the periodic loop placement.
`BrepConverter.TryRecoverFittedParameterLoop` exposes the same path for
portable edges and trims.

`SurfaceParameterCurves.TryRecoverFoldedEdge` constructs a UV spline
from the spatial edge's one-sided jets on a cylinder or cone. It uses
degree-seven Hermite pieces in angle and height or in the face's
quarter-arc spline chart. The edge's knot intervals and crossed
quarter lines define the pieces. Convert can write the recovered UV
curve directly for a portable edge.

`SurfaceParameterCurves.TryTraceWoundEdge` follows azimuth and height
continuously in a multi-turn cylinder or cone chart, with four spline
parameter units per turn. Its piecewise cubic UV spline keeps the edge
parameter and one-sided derivatives at corners. `TryRecoverWoundLoops`
aligns the outer strip and places each hole on a unique turn.
`BrepConverter.TryRecoverWoundParameterLoops` assembles those trims from
portable edges. The assembly overload with a vertex table splits long
spline edges before trace construction and returns the expanded edge
indices. On a complete record, `SplitLongWoundEdges` rewrites every
incident trim, including its radial occurrence indices and active
parameter window. Tess can use curved or subdivided sides in a four-sided
grid when the opposite sides have matching sample counts.

For a direct affine face, `Plane` carries the parameterization and its modeled
rectangle is explicit. Convert constructs a bilinear support in the same UV
units for kernel operations. The portable face stores its plane definition
and rectangle without a spline payload.

The first B-rep record version represents affine planes, spline surfaces, and
segment, circle, ellipse, polyline, spline, and guided surface-intersection curves. Spline records can store Cartesian
controls with positive weights or homogeneous numerators with signed or zero
weights. The record schema and SolidCore interchange formats have separate
versions.

Standalone surfaces expose point and first-partial evaluation through
`ISurface3d`. `SurfaceConverter` exchanges planes, cylinders, cones,
spheres, tori, splines, and placed revolutions with their portable data.
`PlanarSurface3d` retains the tangent
vectors that set its UV units. A plane built from three points also retains
those points on export. Placed circular surfaces use radians for their
angular parameters. Homogeneous surface records keep signed and zero
weights and their numerators. B-rep face forms use polynomial or positive-weight Cartesian splines.
A placed revolution retains its profile, axis, homogeneous placement, and UV
order. Ball-patch records map to `BallPatchLabel`. The label describes the
sphere while the associated face support supplies the UV chart.
An intersection curve carries both support definitions, a guiding curve,
and an acceptance tolerance. Its spatial parameter follows the guide.

For each modeled face the tessellator works on its UV chart and shares its
boundary point indices with neighboring faces. Meshes are derived output.
Ops gets dimensions and mass properties from kernel geometry. Rendering and
interaction belong to hosts.

The SolidCraft submodule pins the vendored SolidCore source. Rust reference tools and
outputs belong to the test suite. The five product projects compile as managed
.NET libraries with no native runtime dependency.

[SolidCore layer design](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/docs/layers.md)
· [First conformance slice](../porting/hollow-cylinder.md)
