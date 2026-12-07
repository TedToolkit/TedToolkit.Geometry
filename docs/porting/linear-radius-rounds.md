# Linear-radius rounds

`ExactRoundBuilder.TryCreateLinearRadiusRound` accepts two intersecting planes,
signed starting offsets of the same nonzero magnitude, and a nonnegative final radius.
It projects the two hints onto the sharp edge. Its output spans the original
planes normal to the edge at those stations. U measures distance along the
sharp edge. V runs from the first contact line to the second.

The rolling ball centers follow a line `c(s)` while the radius `r(s)` changes
linearly. A unit normal `n` on the tangency circle satisfies
`dot(n, c′) = −r′`. The circle has center `c − (r r′ / |c′|²)c′` and radius
`r √(1 − r′² / |c′|²)`. Its rays form a cone, or a cylinder for a constant
radius. The managed builder intersects those rays with the original end
planes to create rational conic end profiles. The projective denominator is
the same at both ends, so the two profiles form an exact rational ruled
surface. The straight contact lines lie on the original supports.

`ExactRoundBuilder.TryRoundEdge` uses this construction on one edge of a
rectangular B-rep. The two radii correspond to its start and end vertex IDs.
The conic end sections are shared with the clipped planar caps, and the rails
are shared with the adjacent sides. Equal endpoint radii use the existing
constant-radius operation. A zero endpoint collapses an end section onto the
original vertex. The two contact rails reuse that vertex and the envelope has
a singular UV boundary in place of the conic edge. This representation also
applies to an envelope made as an open sheet. The output has its own topology
IDs.

The pinned `FilletSession` probe applies degree-one B-spline laws with
increasing and decreasing radius. Tests compare topology, cap contacts,
surface samples, area, volume, and welded meshes. They also integrate the
envelope of the balls independently, verify the oblique patch's normals and
tangency equations, and reopen the closed solid from STEP. One replay starts
from a rotated sharp box reopened from STEP. The zero-radius cases replay the
four native legs of `linear_radius_to_zero_closes_a_box_round_to_the_corner`.
TUnit checks both taper directions, the singular trim after AP242 import, the
mesh at the tip, and the removed volume by direct envelope integration.

[Spline radius laws](cubic-radius-rounds.md) add bounded fits for nonlinear
straight-edge envelopes and planar end clipping. [Perimeter junctions](variable-edge-junctions.md)
join adjacent linear-radius envelopes around a planar polygonal cap.
