# STEP curve replicas and toroidal charts

`StepGeometryReader.ReadTransformation` reads the pinned SolidCore
uniform 3D Cartesian operator into a `Transform3d`. The translation
uses the context's length unit and the scale is dimensionless. The
supplied second axis can select the reflected orientation. A
`StepCurveReplica` retains its parent and the operator. Evaluation
keeps the parent's parameters and knot sides. Position uses the full
operator and derivatives use its linear part.

`ReadEdge` bounds STEP line, circle and ellipse supports, including
proper replicas, using their vertices. An open line with a conflicting
`same_sense` flag follows its vertices and reports the mismatch. A conic
uses the flag to select its directed arc, including a full turn when
its vertices coincide. For line edges the managed `LineSegment3d`
uses its usual parameter interval [0, 1]. Circle and ellipse edges
retain radians. `ReadEdgeUse` resolves nested orientations against
one shared edge instance using the original STEP vertex IDs. This reader
validates endpoints against the support.

`ReadPlanarFace` reads one `ADVANCED_FACE` or `FACE_SURFACE` on an explicit
plane into a single-face B-rep sheet. It resolves ordered `EDGE_LOOP`
uses, puts the explicit outer bound first, and combines bound and face
orientations. A conic edge uses an exact homogeneous spline for both the
spatial edge and its projected UV trim. Its analytic circle or ellipse
remains available as an edge label. The returned record checks shared
vertex incidence and matching trim intervals.

`ReadSurface` reads horn, spindle and signed-major-radius toroidal
charts as `ToroidalSurface3d`. The two coordinates are angles in radians,
including when these surfaces are used by pcurves and rectangular trims.
The signed radial coefficient switches side at the rotation axis.
`ToroidalSurfaceRecord` preserves the radii, frame and optional
`select_outer` flag through JSON. Like SolidCore's standalone evaluator,
the C# evaluator uses the full angular chart. The shell importer takes
the branch of a winding face from its boundary and preserves that
bounded geometry as a placed revolution. Ordinary ring tori use
`TorusSurface3d` and the `torus` record kind.

| Pinned SolidCore behavior | Managed evidence |
| --- | --- |
| `curve_replica_is_its_parent_moved_and_scaled`, `curve_replica_scales_its_placement_with_the_file_units` | Points, first and second derivatives of rotated, reflected and nested replicas. The tests also cover one-sided polyline tangents, inch units and directed periodic trims using either parameter or Cartesian selections. |
| `an_edge_on_a_curve_replica_is_the_moved_curve`, `map_edge`, and `oriented_edge` | The native record is unchanged when a planar sheet's first line is replaced by a replica. The managed tests compare the edge points, endpoint IDs, normalized line derivative and use direction, plus a seam-crossing half-circle with the same geometric tangent direction. |
| `face` and `bound` on explicit planes | A rectangle, half-disk, and rectangle with a hole round trip through JSON and the kernel. pinned SolidCore independently verify the measured areas. The [planar tessellation tests](planar-tessellation.md) compare the welded mesh of each sheet with SolidCore. |
| The toroidal cases in `geom_tests.rs` | Ring, horn, spindle, zero and negative major radii. Tests check signed points, first partials, both flag values and JSON round trips. |
| Toroidal `param_kinds` and bounded reader depth | An inch-and-degree pcurve lift and rectangular trim, plus rejection of cycles, parallel axes, nonpositive scale, non-uniform operators, invalid tube radius and an unknown branch flag. |

The [Rust probe](../../tests/Reference/SolidCore/src/step_instances.rs) and
[TUnit
tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepInstanceReaderTests.cs)
read the same [STEP fixture](../../tests/Reference/Step/step_instances.stp).
It uses a half-turn in U and reverses V around a half-turn to compare the
negative major radius against a positive spindle. C++ derivatives are
converted to radians. The zero-major-radius chart and the STEP flag are
compared to SolidCore. The SolidCore record uses a rational spline for the
half-circle, so its derivatives are compared as tangent directions at the two
ends and midpoint.

General STEP body and shell assembly, tolerance repair, spline edge
input, and STEP writing remain open.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-instances --output .reference/step_instances.solidcore.json
TEDTOOLKIT_STEP_INSTANCES_SOLIDCORE_REFERENCE="$PWD/.reference/step_instances.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepInstanceReaderTests/*'
```
