# Rigid mesh placement and NURBS grids

## Rigid mesh placement

`BrepMesh.TransformRigid` translates and rotates an already evaluated mesh.
The method maps each vertex once, rotates corner normals, and retains
triangle winding, shared edge indices and source face incidence. An identity
returns the original mesh. The managed entry point checks that the map is a
proper rigid motion, which is a precondition of SolidCore's plan transform.

`BrepMesh.GetFacesWithTriangles` returns one flag per source face from the
evaluated mesh data. A face is counted if a triangle references three valid
vertex indices and the face index is in the requested range.

The [placement tests](../../tests/TedToolkit.Geometry.Tests/TessTests/BrepMeshPlacementTests.cs)
compare the transformed positions, normals and edge samples of the pinned
plan's NURBS and revolved faces. The separate coverage test reproduces
SolidCore's malformed triangle and face-index cases. The tests also check
that a managed box keeps its area, signed volume and connectivity.

## Reusable tessellation plans

`BrepTessellator.Prepare` prepares a body once for CPU evaluation of one or
more placements. The plan keeps edge samples at their shared positions and
stores the face parameters of triangle corners. Interior samples that lift
directly from the chart are evaluated on demand. A constraint with an authored
spatial witness retains that witness.

```csharp
var options = new BrepTessellationOptions(0.02)
{
    RefineSurfaceInterior = true,
    IncludeCornerNormals = true,
};
var plan = BrepTessellator.Prepare(record, options);
var firstMesh = plan.Evaluate();
var secondMesh = plan.TransformRigid(Transform3d.Identity.Translate(new(5, -2, 7))).Evaluate();
```

The plan uses welded positions and preserves independent normals at triangle
corners. `PrepareAvailable` includes sheets and wires and carries refusal
diagnostics through every evaluation. The [prepared plan tests](../../tests/TedToolkit.Geometry.Tests/TessTests/PreparedTessellationTests.cs)
compare the native cylinder's mesh measures, face coverage, and edge incidence
and verify that positions and normals agree with the direct managed mesher.

`SurfaceTessellationPlan` accepts an authored surface chart, UV nodes, and
oriented triangles per face. A node can retain a fixed position even when its
normal comes from the surface. A face supplied entirely as positions can also
carry authored normals. An unavailable evaluation omits that face and reports
its source index. The [authored plan tests](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceTessellationPlanTests.cs)
check rational and revolved charts, fixed edge positions, open end spans,
reflections, rigid placement, and directional or area-weighted spline pole
normals. Face-local vertices remain separate across faces, and a spline pole
can carry a different normal in each triangle while sharing its position index.

## NURBS grid preparation

`NurbsMeshGrid.EstimateLines` divides each nonempty knot span. The maximum
second-derivative control length across the pole rows estimates the spacing
in one direction. Every knot remains a grid line. A requested maximum step
may tighten the estimate up to the subdivision limit. The curvature cap count
reports the spans where this limit shortened the estimate.

`NurbsMeshGrid.Create` retains the grid around an optional parameter window
and checks model-space distances at the four side midpoints and both diagonal
midpoints of each cell. It splits an entire row or column when a sample exceeds
the criterion. A side can request a split independently. If only a diagonal
fails, the direction with the larger side error is split first.

The managed implementation contracts the control net once per U sample and
reuses the V basis. The refinement pass holds three sample rows at a time and
normalizes rational weights of the active patch if the globally normalized
weights lose too much precision. The returned diagnostics distinguish the
initial curvature cap and a refinement stopped by available point count,
rounds or representable parameter spacing.

The [grid tests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshGridTests.cs)
compare grid lines and refinement counts with the
[pinned Rust observations](../../tests/Reference/geometric_queries.solidcore.json).
The fixtures include a bicubic bumpy patch, a rational quarter cylinder, a
bilinear twist and a cropped parameter window. Independent tests measure
every midpoint on the prepared grids and check the directional estimate on
the bicubic patch.

### Source mapping and SIMD verification

The current reference is selected by [solidcore-pin.json](../../solidcore-pin.json).
The mappings below cover the row sampler and its grid and mesh callers.

| Rust file and entry point | C# file and entry point | Behavioral comparison |
| --- | --- | --- |
| [`grid.rs::grid_lines`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/grid.rs) and [`trim.rs::{refine,eval_grid}`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/trim.rs) | [NurbsMeshGrid.cs](../../src/TedToolkit.Geometry.Tess/NurbsMeshGrid.cs), `EstimateLines` and `Create` | [NurbsMeshGridTests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshGridTests.cs) compare knot-span lines, span caps, grid counts, and edge and diagonal midpoint errors. |
| [`surface.rs::{NurbsSurface::new,basis}`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/surface.rs) and [`trim.rs::eval_rows`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/trim.rs) | [SplineGridRows.cs](../../src/TedToolkit.Geometry.Tess/SplineGridRows.cs), shared by [NurbsMeshGrid.cs](../../src/TedToolkit.Geometry.Tess/NurbsMeshGrid.cs) and [NurbsGridClipping.cs](../../src/TedToolkit.Geometry.Tess/NurbsGridClipping.cs) | [NurbsMeshGridExtremeWeightsTests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshGridExtremeWeightsTests.cs) compare public mesh grid sizes, refinement, triangle counts, and sampled coordinate bits or nonfinite classes. |
| [`trim.rs::mesh_trimmed`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/trim.rs) and [`error.rs::MeshError`](../../externals/solidcraft/solidcore/crates/nurbs-grid-mesh/src/error.rs) | [NurbsSurfaceTessellator.cs](../../src/TedToolkit.Geometry.Tess/NurbsSurfaceTessellator.cs), `TryTessellate`, and [NurbsMeshingFailure.cs](../../src/TedToolkit.Geometry.Tess/NurbsMeshingFailure.cs) | [NurbsTrimmedMeshTests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsTrimmedMeshTests.cs) check winding, edge incidence, mesh measures, sampled deviation, refusal kind, and the reported open cell. |

Public [grid-line regression cases](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshGridLineParityTests.cs)
cover the native raw curvature norm, multiply-before-divide parameter
placement, and coincident rounded stations. The preparation window takes
the last station at its lower boundary and the first at its upper boundary.
The [tiny mesh regression](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshAreaParityTests.cs)
exercises the native raw squared-area predicate. On the pinned square with
side length 1e-100 it drops all 32 triangles.

The row sampler forms `[x*w, y*w, z*w, w]` before contracting the U
and V basis values in that order, followed by separate XYZ division by W.
The scalar and Vector256 paths retain the same multiplication and addition
order, including zero basis factors and IEEE underflow and overflow.
The refinement measurement preserves the Rust `lerp`, Euclidean norm, and
`f64::max` treatment of NaN. These choices can affect grid subdivision
and which triangles survive when a weighted sample is nonfinite.

The [extreme-weight Rust probe](../../tests/Reference/SolidCraftCore/src/nurbs_mesh_extreme_weights.rs)
calls `mesh_trimmed` on six surfaces with subnormal, large, and mixed
weights, including weighted overflow and denominator underflow. Regenerate
its [bundled observations](../../tests/Reference/nurbs_mesh_extreme_weights.solidcore.json)
with `Geometry.Reference current --fixture nurbs-mesh-extreme-weights`
using the [pinned reference build procedure](README.md#rust-reference-build-lifecycle).
The managed regression calls `NurbsSurfaceTessellator.Tessellate` with the
same authored trim and compares nine evaluated interior positions per case.
Finite values and infinities are compared bit for bit. NaNs are compared by
class because payloads can vary across runtimes.

The frozen homogeneous arithmetic candidate passed all 80 targeted Release
tests in each mode against the pinned fixtures. The hardware probe confirmed
Vector256 acceleration for the SIMD run and disabled intrinsics for the scalar
run.
[SIMD verification](../../.reference/port-verification/homogeneous-grid-v3-20261211/native-simd/verification.json) ·
[Scalar verification](../../.reference/port-verification/homogeneous-grid-v3-20261211/native-scalar/verification.json)

The same candidate passed all 17,447 Geometry tests in the unfiltered
Release run. The solution Release build reproduced the frozen Geometry
assemblies with no warnings or errors. Sketch passed its 260 unfiltered
tests using the same Geometry kernel assembly.
[Geometry Release receipt](../../.reference/port-verification/homogeneous-grid-v3-20261211/batch-receipt.json) ·
[Sketch verification](../../.reference/port-verification/homogeneous-grid-v3-20261211/sketch/verification.json)

The NURBS grid, trimmed mesh, dense mesh, and refusal probes reuse the inputs
in `tests/Reference/SolidCore/src/nurbs_mesh_grids.rs`,
`nurbs_trimmed_mesh.rs`, and `nurbs_mesh_refusals.rs`. The replay from the
current pin produced the same 352 values in 28 rows as the corresponding
historical rows, including the recorded mesh and refusal dispositions.
[Pinned replay and capture metadata](../../.reference/simd-overlap/native/)

Before the homogeneous arithmetic port, the scalar Release profile showed
620 of 2,491 samples in the dense rational
grid workload included `SplineGridRows.Evaluate`. On .NET 10.0.16 with
Vector256 acceleration, two alternating-process comparisons reduced median
public grid time by 13–23% for the dense patch and 14–30% for the small patch.
The last comparison used the frozen Release candidate. Its medians were
9.52 ms to 7.37 ms for the dense patch and 346.50 µs to 244.19 µs for the
small patch.
[Profile](../../.reference/simd-overlap/mesh-scalar-profile.json) ·
[Final timing samples](../../.reference/simd-overlap/final-timings/summary.json)

For that earlier candidate, the scalar baseline, SIMD candidate, and hardware-disabled fallback
each passed 74 Release tests using the current Rust captures. The coordinate
probe compared all output bits at 257 U positions for masked and unmasked
rows, including signed zero and extreme rational weights. The results
agreed on all three paths. The same frozen candidate passed all 710 tests
in the broader tessellation Release group using the bundled fixtures.
[Fallback verification](../../.reference/simd-overlap/fallback-native-tests/verification.json) ·
[Tessellation Release results](../../.reference/simd-overlap/tess-release-tests/summary.json)

The unfiltered Release run of that frozen Geometry candidate passed
all 17,441 tests. The solution Release build completed with zero warnings
and errors and reproduced the frozen Geometry assemblies. Sketch passed
all 260 unfiltered Release tests using the same Geometry kernel assembly.
[Geometry Release receipt](../../.reference/port-verification/simd-spline-grid-20261211/batch-receipt.json) ·
[Sketch verification](../../.reference/port-verification/simd-spline-grid-20261211/sketch/verification.json)

## Structured B-rep face grids

Set `BrepTessellationOptions.UseStructuredFaceGrids` to request a structured
mesh through `BrepTessellator.Tessellate` or `TessellateAll`. The chart of an
eligible curved face or planar face with a side length target lies inside
its active parameter bounds. On a rectangle, matching samples on opposing sides
anchor the interior lines. Each side is joined to the interior grid in
parameter order, retaining the original shared edge indices. A face straight
across one axis can use a single strip when both end sides contain only their
endpoints.

On a nonrectangular loop with four corners, a Coons blend lays out the
interior in parameter space. Spatial distances place samples along each side.
A transition row bridges large differences between a side's density and the
next grid row. The model-space chord test can add lines, and every triangle
must have the same winding before the blend is accepted.

For a concave outline or a face with holes, the cut grid retains rectangles
separated from all boundary loops by a clearance in the surface metric.
The remaining band uses constrained triangulation with its original boundary
and the edge of the retained grid. Both parts share vertex indices.
Concave chart extrema start axis-aligned traces. A trace stops at the
boundary, an earlier trace, or a head-on meeting. Those partial lines guide
the cut grid in addition to the full parameter lines. A finite side target
supplies the tolerance for treating nearby opposing lines as a head-on pair.

The patch route first tries a butterfly layout on a single convex outline
or collars around holes on eligible curved faces. Interior cuts are sampled
once. Both adjacent patches use the same indices, including junctions where
a cut terminates along another. The mesh verifies edge incidence before using
the stitched result and otherwise proceeds with the whole-face cut grid.
The final per-patch fallback uses the managed constrained chart refinement
and angle shaping. It treats sampled cuts as fixed boundaries during that
step. After assembling a curved face, sag refinement splits both triangles
on a failing interior edge together. It uses the normal deviation and
ignores a pole's free coordinate when averaging a sample. A diagonal
flip can improve the normal fit while retaining the boundary, winding,
and measured sag of the surface.

Curved adaptive charts can place an off-range trim sample on the nearest
parameter boundary if the estimated model-space departure is within the
largest tolerance of the face's incident edges and their vertices. The
estimate sums each parameter departure times its surface speed at the
boundary. Periodic parameters are wrapped for evaluation while their chart
copies keep separate indices. Beyond the tolerance, tessellation names the
face, parameter pair, and estimated distance in its error.

Unsized planar faces, generated periodic cuts, charts outside the active
bounds, and faces without a usable grid use the existing chart triangulation.
Interior refinement and minimum-angle shaping take precedence. The
[grid assembly tests](../../tests/TedToolkit.Geometry.Tests/TessTests/StructuredFaceGridTests.cs)
compare the complete chart triangle list and interior parameters with
[pinned Rust](../../tests/Reference/structured_face_grid.solidcore.json).
A closed cylindrical sector checks that each spatial edge segment belongs
to two incident faces through the public mesher. The
[Coons tests](../../tests/TedToolkit.Geometry.Tests/TessTests/CoonsFaceGridTests.cs)
cover transition rows, winding, corner selection, refinement, and refusal
against [pinned Rust](../../tests/Reference/coons_face_grid.solidcore.json),
and exercise the public mesher on planar and curved trapezoids.
The [cut grid tests](../../tests/TedToolkit.Geometry.Tests/TessTests/TrimmedFaceGridTests.cs)
compare interior vertices and facet counts with
[pinned Rust](../../tests/Reference/trimmed_face_grid.solidcore.json), and
check exact coverage and boundary edge incidence.
[Trace tests](../../tests/TedToolkit.Geometry.Tests/TessTests/FaceChartTracesTests.cs)
compare endpoints and the ordered stop graph with
[pinned Rust](../../tests/Reference/trimmed_face_traces.solidcore.json).
[Partition tests](../../tests/TedToolkit.Geometry.Tests/TessTests/FaceChartPiecesTests.cs)
compare cut segments, shared nodes, ordered patch rings, and hole ownership
with [pinned Rust](../../tests/Reference/trimmed_face_pieces.solidcore.json).
The cross and untouched-hole cases also check the same topology after a
large translation in parameter space. The signed areas used to assign
patches and holes are computed from local offsets.
[Sag tests](../../tests/TedToolkit.Geometry.Tests/TessTests/StructuredMeshSagTests.cs)
compare split sites, flips, held-boundary residuals, and collapsed coordinate
handling with [pinned Rust](../../tests/Reference/structured_mesh_sag.solidcore.json).
[Pole range tests](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceChartPolesTests.cs)
compare admission and refused distances with
[pinned Rust](../../tests/Reference/tessellation_pole_ranges.solidcore.json).

## Trimmed NURBS face meshes

`NurbsSurfaceTessellator.Tessellate` accepts one or more closed boundary
polylines, each with authored positions and UV coordinates. The loop of
greatest absolute UV area is the outline. Other loops are holes. The
tessellator normalizes loop winding and places an additional line through
a loop wholly inside one grid cell. It adjusts UV samples by a small
offset near grid lines while retaining the original spatial positions.

Boundary segments are split where they cross grid lines. Each split
point stays on its authored model-space chord. The inside of each uncut
cell is classified by row crossing parity. Cut cells connect successive
boundary chains along their perimeters and clip polygon ears. A small
polygon whose first triangulation faces more than 60 degrees away from
the surface is retriangulated to improve its worst spatial orientation.
Degenerate facets at a collapsed pole are removed. A cut-cell facet is
also dropped when an authored boundary vertex and its grid copy are
coincident within floating-point rounding.

`NurbsSurfaceTessellator.TryTessellate` shares the same grid and clipping path.
On refusal it reports the failed check and publishes no mesh. A cell whose
trim chains cannot close reports its zero-based U and V indices. The
[refusal observations](../../tests/Reference/nurbs_mesh_refusals.solidcore.json)
record the open cell along with missing loops, a collapsed hole, malformed
samples, and an invalid tolerance. The throwing entry point remains available
for callers that handle these failures as exceptions.

The [trimmed mesh tests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsTrimmedMeshTests.cs)
cover a disk, reversed winding, a regular and subcell hole, a reflex
corner, a rational cylinder, a torus hole and a collapsed dome. Spatial
boundary checks include neighbors using grids of different densities.
Those neighbors meet at the same authored polyline and can have
different subdivisions along it. Performance on the native dense
surface benchmarks remains open.

## Mesh deviation and local surface projection

`NurbsMeshDeviation.Measure` measures each triangle at seven barycentric
samples. Each sample seeds `BSplineSurface.FindFootNear` with interpolated
UV coordinates. The search confines the result to the active parameter
domain, solving along the remaining free parameter if a step hits a domain
side. The reported distances are to evaluated surface points. Measuring
an edge on an authored polyline includes the error of that polyline.

[Deviation and foot tests](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshDeviationTests.cs)
compare the local projection, Greville seed, and error report with
[pinned Rust](../../tests/Reference/geometric_queries.solidcore.json).
The curved trim cases independently check the measured error against
the requested tolerance.
