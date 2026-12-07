# Uniform rounded boxes

`BrepPrimitives.CreateRoundedBox` builds a closed rounded solid from the frame
and full extents of a cuboid. A single positive radius is applied to the
twelve edges. An inset of one radius at each end must leave a positive span
on every axis.

The eight ball centers are the corners of the inset cuboid. Each octant
shares its three great-circle sides with cylindrical edge rounds. The corner
charts use the same pole convention at both ends of each cylinder. Extruding
a corner's section gives both cylinder trims the same spatial parameterization
as its adjacent ball patches. Straight rails bound the six planar sides and
are also shared with the cylinders. Every spatial edge has two face uses with
opposite traversal. Each spherical face has one additional collapsed UV trim.

The reference probe runs the pinned `FilletSession` on all twelve edges of
two boxes, checks the resulting B-reps, and records topology, area, signed
volume, face samples, and welded mesh statistics. TUnit compares the model
with all 26 sampled face positions, including a managed result built in a
rotated frame. It checks shared-edge lifts and tangency at three parameters
per edge and repeats the measurements after Record and STEP exchange. The
welded mesh has Euler characteristic two, with all faces represented and no
open edges or inconsistent edge uses.

For inset lengths `a`, `b`, `c` and radius `r`, the area is
`2(ab + bc + ca) + 2πr(a + b + c) + 4πr²`. The volume is
`abc + 2(ab + bc + ca)r + πr²(a + b + c) + 4πr³/3`. The tests use these
formulas in addition to the native measure and mesh results.

The [selected-edge operation](selected-box-rounds.md) accepts an existing
rectangular B-rep and uses this construction when all edges are selected.
Variable radii and general support clipping remain open.
