# Profile sweeps

`BrepPrimitives.CreateRotationalSweep` revolves bounded spline curves
about an axis by a positive angle per step, with at most one complete
turn. It uses the supplied curve direction for an open profile and the
outer and inner loop orientations for a closed profile. The full-turn
path recognizes a semicircle about its diameter as a sphere, joins
the final station to the first, and omits radial cap faces. A radial line
sweeps into a planar sector or annulus. Profile edges on the axis have
no swept wall. Where a vertex on the axis bounds a curved wall, the UV
orbit collapses to a singular trim.

With a finite partial turn, optional radial caps use the closed planar
regions supplied by the curves. The geometry of the boundary curves
remains rational. Loop containment and axis-interior classification use
projected curves at the requested model tolerance. A plane containing
the axis can meet a profile along its boundary. An intersection through
the interior is rejected. Multiple steps are supported for open
profiles and for closed profiles without radial line segments. The
pinned native route rejects repeated rectangular and triangular radial
profiles and allows repetitions of a single radial line. Multiple
partial rotational steps require `capEnds: false`.
Moving sweeps execute at most 4,096 steps. A stationary translation
returns its section directly, and a single full rotation dispatches to
the full-revolution route.

`BrepPrimitives.CreateLinearSweep` translates the profile by the signed
distance along the unit direction per step. It retains one wall band
per step and, for closed profiles, can cap the first and last stations.
Profiles can include holes or enclose separate regions. The boundary
shares inter-step edges, and disconnected solids have separate bounded
regions and exterior shells. Capped sweeps require at least one step.

A single orthogonal line sweep uses a unit-square chart. Other single-step walls
use the step length in U. For a closed circle, the V domain spans the circumference
when the transverse displacement across the entire step fits within the model
tolerance. General extrusion walls use a unit V domain. The spline wall preserves
the supplied profile and displacement across these chart choices. The pinned
near-axis case at `5e-5` degrees over `1000` model units preserves about `0.000873`
units of transverse displacement and uses the general extrusion chart.

```csharp
using TedToolkit.Geometry;

var profile = new Circle3d(Frame3d.Identity, 2).ToBSplineCurve();
var extrusion = BrepPrimitives.CreateLinearSweep([profile],
    new Vector3d(1, 0, 1), distance: 1, repetitions: 3);

var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, 10), 0, Math.PI)
    .ToBSplineCurve();
var sphere = BrepPrimitives.CreateRotationalSweep([arc], default,
    new Vector3d(1, 0, 0), sweepDegrees: 360);
```

## Cornered paths

`BrepPrimitives.CreateCorneredSweep` takes a closed planar section at the
start of a `SweepStationPath`. At a line-to-line corner it builds one
shared section in the bisecting plane and uses exact ruled walls on
both legs. Circular pieces with tangent joins use an exact revolution.
An open path has planar end caps. A closed path must close along
matching tangents, and its last section reuses the first.

An end scale is available on open line paths. Twist, guide rails,
helices, scaled arcs, and a corner at an arc endpoint are unsupported.
The [pinned SolidCore cases](../../tests/Reference/cornered_sweep.solidcore.json)
compare volume, topology and miter geometry. TUnit also validates
the Record trims and welded Tess output.

## Sweep frames and rotational axis checks

`SweepPathQueries.TryGetTranslationMotion` and
`SweepPathQueries.TryGetRotationMotion` return the local start and end
frames and the rigid world-space transform. For a translation the frame's
Z axis follows the displacement and its X direction is resolved from
the least-aligned world axis. For a rotation X follows the oriented axis
and Y points radially outward. A radial frame requires a point off the axis.
`GetRotationSweepTransform` supplies the rigid rotation independently.
`IsRotationSweepClosed` evaluates the accumulated angle of repeated steps.

The primitive rotation checks its coplanar axis against the actual trim
curves of the prepared profile. A positive-width interval inside a cap
blocks the sweep. Isolated touches and coincident spans retain their
boundary classifications. A transverse axis uses a separate point-in-face check.
[Pinned SolidCore observations](../../tests/Reference/sweep_motion.solidcore.json)
include oblique axes, nearly closed repetitions, thin curved sections,
and spans inside holes.

## Detached terminal topology

`Brep.CopyTranslatedSweepEnd` and `Brep.CopyRotatedSweepEnd` rebuild
selected faces, edges and vertices in a detached B-rep at the end of the
motion. The result includes typed mappings from the source snapshot to
the first corresponding copies. These include face and edge
dependencies. A face carries its original UV trims and modeled chart.
Adjacent selected faces get separate sheets, with a shared source edge
mapped to its copy in the first selected face. Explicit selections of
already copied edges or vertices reuse the mapped copies.

Full rotations can copy edges and vertices at their original positions.
Face copies require a terminal support, which a full turn omits. The
body tolerance sets the translation threshold for face supports.
The [pinned Rust observations](../../tests/Reference/sweep_end_topology.solidcore.json)
cover detached sheets, wires and vertices, adjacent faces, a rotated
annulus, full turns and the repetition boundary.

## Sweep result cleanup

`Brep.IsFaceBoundaryDegenerate` checks collapsed edges and collects
overlap spans from the other face edges. A closed support with only
vertex loops retains its area.

`Brep.RemoveIsolatedInnerSlits` applies the isolated-slit cleanup used
by SolidCore's whole-body translation. Two opposite uses of one open
edge in an inner loop become separate vertex loops at that edge's
endpoints. An anchored cut or an ordinary hole keeps its existing
boundary. The [pinned comparisons](../../tests/Reference/sweep_cleanup.solidcore.json)
include the native Euler edit and the resulting face, edge, vertex, and
loop counts.

`Brep.SqueezeFace` releases a selected face's unused boundary as wire
topology and applies the local stitch. Its result identifies deleted
vertices and edges in the source and surviving split edges in the
result. `Brep.RegularizeTranslatedSweep` checks the supplied sweep faces
at one quarter of the body tolerance, squeezes the degenerate ones at
the body tolerance, and then removes isolated slits. [Pinned squeeze
comparisons](../../tests/Reference/face_squeeze.solidcore.json) cover
both isolated and shared boundaries, split edges, and multiple selected
faces.

## Native mapping and verification

| Native entry point | Managed entry point | Pinned regression |
| --- | --- | --- |
| `SmApiCreateRotationalSweep`, `SmApiCreateRotationalSweepWithRepetitions`, and `SmPrimitiveCreation::CreateRotationalSweep` | `BrepPrimitives.CreateRotationalSweep` | `TestSmCreateRotationalSweep` |
| `SmApiCreateLinearSweep` and the single-step `SmPrimitiveCreation::CreateLinearSweep` route | `BrepPrimitives.CreateLinearSweep` | `TestSmCreateLinearSweep`, `TestSmCreateLinearSweepPlane`, `TestSmCreateLinearSweepCylinder`, `TestSmCreateLinearSweepOblique` |
| `SmApiCreateLinearSweepWithRepetitions` and the repeated `SmPrimitiveCreation::CreateLinearSweep` route | `BrepPrimitives.CreateLinearSweep` | `TestSmCreateLinearSweepRepeatedCapped` |

Each native test maps to one TUnit test. The rotational test includes
the original constant-profile and zero-step capped linear failures.
Its supplemental cases compare capped and open profiles, axis
incidence, full turns, and repeated bands. The repeated linear test
compares all six original rectangle, annulus, and two-circle solids
in perpendicular and diagonal directions. The other linear tests compare the
closed semicircular profile, a planar sheet, the axial circular chart, and
the oblique, near-axis, negative-distance, and uncapped repeated cases.

The comparison matches vertices, sampled edges, directed loops, shells,
and regions. It compares planar supports in model space and curved
supports after chart normalization within `1e-10` model units. The
managed surfaces expose spline charts. Area and signed volume are
integrated over the actual boundaries and compared to native mass
properties within `1e-4` relative tolerance. The volume is also compared
to closed-form values from the original profiles.

```sh
for fixture in closed_profile plane cylinder oblique; do
done
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/Create*SweepTests/*'
```

In PowerShell, set the same environment variables to absolute paths
before running the TUnit command.
