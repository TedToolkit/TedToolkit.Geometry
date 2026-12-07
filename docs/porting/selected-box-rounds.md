# Selected edge rounds on rectangular solids

`ExactRoundBuilder.TryRoundEdges` accepts a sharp rectangular B-rep and edge
IDs from that snapshot. Any nonempty subset of the twelve edges can use a
common radius, provided the trimmed spans fit within the box. The overload
that accepts `BrepEdgeRound` applies a separate constant radius to each group
of connected selected edges. Selected edges that meet at a vertex share a
radius. The operation returns a new solid. It recognizes the box from its
vertices, straight edges, and planar face loops, including a rotated box
reopened from STEP.

For parallel edges, the solver takes a rectangular section across the chosen
axis. It trims each adjacent pair of sides by the specified radius and joins
the contact points with a rational quarter circle. The section sweeps the
clipped side faces and cylindrical bands between the two original end planes.
Its circular boundaries serve as shared spatial edges with a pcurve on each
adjacent face. The rails are tangent to the retained side faces. The two
planar end cuts remain perpendicular to the cylindrical wall. Each straight
span must remain positive within the model tolerance. Selecting all twelve
edges uses the [spherical corner construction](rounded-boxes.md).

For mixed-axis selections, the treatment at each vertex follows the number
of incident rounds. One cylinder ends in a planar cap. Two meet along an
elliptic section of their diagonal mitre plane. Each cylinder has a rational
UV trim on that shared elliptic edge. Three end on an exact spherical octant.
The radial parameter of the spherical chart is converted to the standard
quarter-circle parameter so the sphere and cylinder lifts agree along their
shared curves. Cylinders trimmed by opposed mitres can keep a positive axial
span even when each maximum inset exceeds half the original edge length.

Surviving faces, straight portions of source edges, and retained vertices
carry their source mass attributes. The returned topology has its own IDs.

The pinned SolidCore probe applies `FilletSession` to a single edge, two
adjacent parallel edges, two opposite parallel edges, and all four parallel
edges. A fifth case rounds one edge beyond half the shorter cross-section
dimension. Native samples are classified against the trimmed faces before
comparison. TUnit checks topology, face samples, shared trim lifts, tangency,
area and volume, welded mesh closure, and STEP round trips. Area and volume
are checked independently by the area and perimeter of the clipped section.

TUnit checks the trim lifts, tangent ball-to-cylinder seams, area and volume
from the local corner pieces, STEP exchange, and closed mesh. An exhaustive
test also checks all 4,095 nonempty selections at a common radius that leaves
adequate clearance everywhere.

The per-edge radius replays cover four parallel rounds of different sizes,
adjacent parallel rounds with one radius greater than half the shared span,
three isolated rounds on different axes, and bodies with separate turns and
ball corners. Tests compare each cylinder and ball radius, shared trim lifts,
native trimmed-face samples and measures, and closed meshes and STEP solids.
Assigning conflicting radii to one edge is an
argument error. Overlapping trims and requests for different radii at a shared
corner return `false`.

SolidCore traces the quartic intersection at a two-cylinder turn with unequal
radii. The unequal three-round regression in `fork_smlib104_unequal_box_corner.rs`
uses a setback fill. The [linear-radius round](linear-radius-rounds.md)
handles a changing radius on one straight edge. [Cubic radius laws](cubic-radius-rounds.md)
also support stationary-endpoint clipping. Unequal junctions and general
fillet clipping remain open.
