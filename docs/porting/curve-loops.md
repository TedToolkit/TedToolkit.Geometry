# Curve loop ordering

`CurveLoops.TryOrder(curves, out ordering, tolerance)` groups the input
B-splines into closed planar traversals. `CurveLoops.TryOrderBounded`
also accepts segments, polylines, and conics. `CurveOperations.TryOrderLoops`
accepts two or more portable curve records. The result stores original
curve indices, a reverse-traversal flag for each use, and the curve count
in each consecutive loop. It also returns a common plane and an
axis-aligned enclosure. The input curves and their order are preserved.
A failed operation returns `false` with a null result.

Each loop starts at the first unused curve in its forward direction.
The closest eligible endpoint strictly within the join distance identifies
the vertex. Eligible endpoints belong to unused curves or to the start of
the current loop. When several eligible endpoints meet within tolerance at
that vertex, the next outgoing tangent in angular order wins. Curvature
breaks nearly tangent ties. A closed curve through the vertex can leave by
either end. The join distance is
the larger of the specified tolerance and the enclosure sphere radius
divided by 1000. The default tolerance is `1e-5`.

The plane normal is estimated from ordered curve samples. The first
loop determines the sign, and the remaining loop normals are aligned
before averaging. The control polygons are checked against this plane
using a strict distance limit of 1000 times the specified tolerance.
Quadratic and cubic Bézier enclosures use the control polygons after
one midpoint split. Interior full-multiplicity knots are checked for
position jumps at the join tolerance. This result supplies traversal
and planarity to subsequent loop containment and topology operations.

The shared-vertex turn rule follows
[`next_round_the_vertex` and `loops_turn_normal`](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore/src/topology/trimming_tools.rs).
The original port followed
[`SmApiOrderCurves`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SM_API/src/SmApiCurves.cpp),
[`SmTrimmingTools::OrderCurvesIntoLoops`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SMLib/src/SmTrimmingTools.cpp),
and [`SmTools::FindFirstPointWithinTolToPnt`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SMLib/src/SmTools.cpp).

## SolidCore verification

The [portable loop tests](../../tests/TedToolkit.Geometry.Tests/PortableCurveLoopTests.cs)
compare with [pinned Rust observations](../../tests/Reference/section_blend.solidcore.json)
for 96 permutations of a square with an interior triangular spline touching
one vertex. They also check disjoint segment and circle loops, endpoint
connectivity, six short-edge joins at a shared vertex, and refusal of
open, noncoplanar, and single-record inputs.
