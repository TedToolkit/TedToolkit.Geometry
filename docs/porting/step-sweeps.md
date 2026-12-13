# STEP swept and offset entities

`StepGeometryRecordReader` reads sweeps and offsets as authored definitions.
A sweep keeps its profile instance ID, optional axis direction or vector
magnitude and unit factors. An offset keeps its basis instance ID, signed
distance in millimeters, and logical self-intersection flag. A curve offset
also keeps the reference direction ratios. Convert follows the profile and
basis references and normalizes directions as it constructs the evaluators.
The [pinned Rust capture](../../tests/Reference/step_sweeps.solidcore.json)
compares these definitions before conversion.

`StepGeometryReader.ReadSurface` reads
`SURFACE_OF_REVOLUTION` into `PlacedRevolutionSurface3d`.
U is the angle in radians about the STEP axis and V is the profile
parameter. `SURFACE_OF_LINEAR_EXTRUSION` uses
`LinearExtrusionSurface3d`, with the profile parameter in U and the
displacement per V unit given by the STEP vector in millimeters.
An angular profile uses radians. A straight profile retains its
unbounded domain and original speed.

`StepOffsetSurface` retains the referenced basis and the STEP
self-intersection logical. Its kernel evaluator offsets along the
oriented unit normal. First partials use the analytic derivatives of
that normal. The C# spline normal code shares the same normalized
cross-product calculation. Nested offsets follow the normal of each
regular intermediate surface, including an orientation inversion.
A zero offset delegates evaluation to the basis. A nonzero offset at
an undefined normal reports an arithmetic error.

`StepOffsetCurve` exposes the normalized reference direction and the
three-state logical. Bounded profiles use `OffsetCurve3d` and unbounded
line offsets keep the line's original parameter speed. Positive distance
follows the source tangent crossed with the reference direction.
A nonzero offset of a parallel line has no defined side. The pinned
SolidCore reader retains the definition but its low-level evaluator
does not evaluate `OFFSET_CURVE_3D`.

Rectangular trims and pcurves derive their axis units from the
sweep's profile or the offset's basis. A revolution with a portable
profile can round trip through `PlacedRevolutionSurfaceRecord`.
An unbounded line revolution can first be bounded through
`ToHomogeneousSplineForm`. `LinearExtrusionSurface3d.ToSplineForm`
creates an exact bounded `BSplineSurface` for compatible profiles
with the same U and V parameters. Offset metadata and unsupported
analytic profiles are available through the STEP reader's evaluators.

During STEP face assembly, an axial circular extrusion uses a cylinder
and a circle revolved around a coplanar axis outside the profile uses a
ring torus. The importer recognizes rational spline circles by testing
planarity, radius, and traversal direction at numerical sample stations.
It also checks knots and span midpoints on short spans. Face orientation
and boundary traversal account for a reversal between the authored and
canonical normals.

Face assembly resolves offsets of planes, cylinders, cones, spheres, and
ring tori as analytic supports. Each offset in a chain uses its basis
normal and is checked for collapse or axis crossing before the next
offset is applied. These rules apply in `ReadPlanarFace`, `ReadShell`, and
`ReadSolid` wherever the resulting support is accepted. `ReadSurface`
continues to expose the authored evaluator, including its parameters.

A near-right cone can support a planar face when both its apex and the
sampled boundary lie within the STEP distance uncertainty of the plane
through its placement origin, perpendicular to the axis. The signed
radius at the widest boundary sample determines whether the plane's
normal reverses the STEP normal. Face assembly adjusts boundary traversal
and signed offsets accordingly. The standalone surface retains its
conical parameterization. The STEP parser requires the absolute half
angle to be strictly below π/2 minus 10⁻¹² radians.

Line, polyline, spline, and conic extrusion faces use exact bounded
tensor-product splines. The translation coordinate V remains the STEP
translation parameter. A line's U bounds come from projecting the
face boundary perpendicular to the translation direction. The reader
projects conic boundaries along the sweep direction into the conic's
plane. A closed conic keeps its authored seam or reserves the largest
angular gap outside the boundary. A winding boundary takes a full
turn. The boundary stations and the profile's projected control hull
determine the V bounds.

Ellipse, circle, and hyperbola forms use rational parameters along the
profile. Their face trims are recovered from the spatial edges in the
constructed chart. Parabola, line, polyline, and spline profiles retain
their own parameter scale. Trimming a profile backwards changes its
normal, which is also used when resolving a signed offset.

Revolution faces store a bounded spline profile in the placed-revolution
label. The importer rotates boundary stations into the meridian plane to
choose the profile interval. Lines keep their authored parameters.
For a conic whose plane contains the axis, the reader can recover the
exact arc from pole to pole on the side used by the face. For open
profiles, it checks the interval extension for axis crossings and stops
at the first crossing. A winding band joins both rims with a shared
meridian seam. A winding cap joins its rim to a collapsed profile end.

| Pinned SolidCore regression | Managed evidence |
| --- | --- |
| `swept_surfaces` | Torus-shaped circle revolution and a circular extrusion, plus unbounded line profiles and a spline extrusion. |
| Offset part of `offset_and_trimmed_surfaces` | Positive and negative cylinder offsets, a nested orientation reversal, a bilinear patch, an offset of a trimmed support, and offsets of swept surfaces. |
| `a_cone_of_nearly_a_right_angle_is_its_plane_and_a_steeper_one_a_cone` | A 10 × 20 × 30 mm box with near-right conical supports of both signs, including a rectangular trim and signed offset. TUnit checks the plane orientation, manifold topology, Record round trip, area, volume, and welded mesh with the pinned Rust import. Boundary and apex distances and the STEP half-angle limit are also tested. A 45° cone retains its analytic support. |
| `offset_curve_reads_and_round_trips` | The reference direction and logical on a circle and on a line. |
| `param_kinds` and invalid geometry cases in `geom_tests.rs` | Mixed inch and degree pcurves, an extrusion trim rectangle, invalid axis and vector references, invalid logical values, and recursive offsets. |
| `topology/swept.rs::{spline_circle,canonical,offset}` | The face cases in [STEP exchange](step-exchange.md) verify canonical supports, orientation, offsets, Record conversion, measurements, and meshes against the pinned implementations. |
| `topology/swept.rs::{extrusion,extruded}` | TUnit compares the domains of a straight sweep and a quadratic spline sweep with SolidCore, then checks points and first partials against the authored STEP surface. The curved boundary uses a different mesh subdivision in C# and Rust. The tests check open incidence, Euler characteristic, and area. |
| `topology/swept.rs::{planar_param,span,bounded}` and `topology_tests.rs::{surfaces_of_extrusion_read_as_splines_or_cylinders,a_loop_round_a_closed_profile_takes_the_whole_turn,a_walk_past_the_start_covers_the_gap_found_before_it}` | Half, full, and oblique elliptic extrusions, parabola and hyperbola walls, polyline profile, and refusal of a sweep within the profile plane. The elliptic prism has a source angular pcurve and recovers a matching trim in the rational chart. |
| `topology_tests.rs::surfaces_of_revolution_read_as_placed_revolutions` and `topology/swept.rs::{revolution_of,conic_side_arc,crossing}` | A slanted line forms a capped frustum around either axis direction, with or without an authored seam. A half circle forms a ball with one meridian. A revolved line cap stops at an authored apex and a half-circle cap infers its pole. TUnit compares the profile intervals, topology, measurements, and welded meshes with SolidCore. |
| Revolution cases of `topology_tests.rs::swept_and_offset_surfaces_are_the_files_own` and `topology/swept.rs::{revolution_of,clip_form}` | Shared STEP fixtures compare off-axis elliptic and hyperbolic bands, a paraboloid written both as an analytic parabola and as a quadratic spline, and an eccentric ellipse clipped at two poles inside its rational quarter arcs. TUnit checks the meridian samples, singular trims, solid point classification, body measures, mesh, and Record round trip. |

The pinned SolidCore import refuses the untrimmed hyperbola wall whose edge
and surface knot spans use independent rational parameters. The
backwards-trimmed circular profile also differs from the pinned reader. The C#
importer follows the trimmed evaluator's inward normal for a positive offset
and checks the result against the geometrically equivalent cylinder from
pinned SolidCore. The pinned reader also reports a degenerate seam on the
elliptic band whose meridian seam is omitted. The C# result is compared with
the same STEP geometry with an authored ellipse seam.

[Pinned SolidCore](../../tests/Reference/step_sweeps.solidcore.json) reads the
[shared STEP fixture](../../tests/Reference/Step/step_sweeps.stp). Its offset
surface evaluator estimates the normal by central differences. The [TUnit
cases](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSweepReaderTests.cs)
also use geometric invariants for orientation, singularities and bounded sweep
conversion through existing records.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-sweeps --output .reference/step_sweeps.solidcore.json
TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE="$PWD/.reference/step_sweeps.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/StepSweepReaderTests/*'
```
