# Planar constrained tessellation

`BrepTessellator.Tessellate` and `TessellateAll` fill planar B-rep faces
in their UV charts. Each consecutive pair of the existing spatial edge
samples becomes a constraint. The output triangles, per-edge sample
arrays and topological vertex indices reference the same mesh vertices.
When a face has two copies of a sample at identical chart and spatial
coordinates, their mesh indices are welded across the output.

The managed triangulator first triangulates the point hull and recovers
the constraints by flipping intersecting free diagonals. It restores the
local Delaunay condition along free edges. Region classification starts
at the unbounded face and changes parity when crossing a boundary
constraint. A slit traversed in both directions remains an internal
constraint. Orientation and incircle tests use a double-precision
filter and an exact binary-integer fallback.

| Pinned SolidCore source and regression | Managed evidence |
| --- | --- |
| `mesher/cdt.rs::square_with_a_hole_keeps_its_boundary` | The square with a square hole retains each boundary span and has mesh area 0.96. A concave case with two holes and 32 generated outlines also check incidence and the free-edge Delaunay condition. |
| `mesher/cdt.rs::crossing_loops_are_refused_unless_lenient` | Strict mode refuses a crossed planar boundary. |
| `mesher/tests.rs::loops_touching_at_a_shared_vertex_bound_the_face` | Two triangular holes touching at a vertex keep both rims and share one mesh index even with separate record vertices. |
| `mesher/tests.rs::a_slit_in_a_trimmed_face_has_the_face_on_both_sides` | The outer rectangle and slit use the upstream coordinates. The mesh covers the whole rectangle and each slit span has two incident triangles. |
| `solidcore_tess::plan` on the shared STEP fixtures | The rectangle, half-disk, and rectangular sheet with a hole match the tested welded incidence and area properties. |

[TUnit planar
cases](../../tests/TedToolkit.Geometry.Tests/TessTests/PlanarTessellationTests.cs)
check the constraints directly.

The fixed-count overload uses the requested number of samples per curved
edge, and the [adaptive overload](adaptive-edge-sampling.md) uses chord,
angle and length criteria. Mesh triangle counts may differ with sampling
and interior refinement. The boundary-only C# path rejects a span that
would need to be split at an intermediate vertex. SolidCore's planar
shape refinement, intersection repair and the curved-surface size and
sag policies remain separate work.
