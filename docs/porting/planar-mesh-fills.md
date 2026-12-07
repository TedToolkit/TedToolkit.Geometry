# Planar mesh fills and quality meshes

## Planar fills

`PlanarMeshTessellator.Triangulate` fills one polygonal region.
`TriangulateUnion` fills the union of several regions. In each region the
largest loop by absolute area defines the outline. Every other loop removes
material from that region. Loop winding is immaterial. A repeated closing
point is dropped, and original input positions remain at the start of
`PlanarMesh.Vertices`.

The tessellator splits crossing constraints and collinear contacts before
recovering the edges of the planar subdivision. It classifies one triangle
per connected set that can be reached across unconstrained edges. Selected
triangles reference one index at each shared site and use counterclockwise
winding. A boundary crossing is appended if the mesh uses it.

[TUnit](../../tests/TedToolkit.Geometry.Tests/TessTests/PlanarMeshFillTests.cs)
ports the hole and crossing-hole examples in
`solidcore-tess/src/lib.rs::reexport_tests`. It also checks a reversed outline,
overlap, abutment, point contact, coincident input, an island in a hole,
and a region bridging a hole. The [pinned observations](../../tests/Reference/geometric_queries.solidcore.json)
record signed area, boundary length, Euler characteristic, and triangle and
site counts. The managed triangulation can use different valid interior
diagonals. Large-input performance at the 500,000-point ceiling has yet to be
benchmarked.

### Indexed planar faces

`PlanarMeshTessellator.TriangulateFace` accepts shared spatial vertices
and loops of indices. The outline's Newell normal defines the orientation
of the generated triangles. Inner loops of either winding are joined to
visible ring vertices by bridges. Ear clipping uses only the supplied
indices and checks triangle area against the input face, including holes.
An unsupported bridge layout raises an argument exception.

The [indexed face tests](../../tests/TedToolkit.Geometry.Tests/TessTests/IndexedPlanarFaceTests.cs)
check directed area and edge incidence for a reflex outline, one and two
holes, reversal and an oblique placement. They also cover invalid input,
an outside hole, explicit closure, and large translations. The managed
projection uses a translated and scaled chart. In one valid two-hole
fixture where pinned Rust stalls after bridging, the managed result
preserves the boundary incidence and exact area.

## Quality mesh

`BrepTessellator.CreateMesh` applies `BrepMeshSpecification` to all faces and
edges of a portable body. It uses a default minimum angle of 25 degrees,
expressed in radians, and a default side target of one fifth of the body
extent. The chord error floor uses the supplied bounding-box diagonal.
A positive finite local size can tighten the active target.

The result is a welded `BrepMesh` with source face indices and shared edge
samples. The mesh carries the managed sampling, refinement, and shaping
diagnostics. A requested angle or length is a refinement target. Sharp
boundary corners and sampling limits can leave a residual.

The [quality mesh tests](../../tests/TedToolkit.Geometry.Tests/TessTests/BrepQualityMeshTests.cs)
compare default sizing, validation, and welded box geometry with pinned
`solidcore_tess::mesh` and `TessPlan::welded`. The
[local size test](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceMeshSizingTests.cs)
reuses the pinned local-field fixture to compare refinement, closure, and
signed volume. Comparisons preserve geometric and incidence invariants
while allowing the two planners to choose their own vertex and triangle
order.
