# Composite curves

`CompositeCurve3d` retains an ordered sequence of
`CompositeCurveSegment` descriptors. Each descriptor contains a source
curve, its traversal sense, and an optional stored outgoing gap. The
source needs a finite natural interval of positive width. Empty composites
have no evaluable parameters. The closure flag describes the traversal
connection between the final and first segments.

The first segment starts at its natural lower bound. Subsequent intervals
are placed end to end using their source widths. `Locate` returns the
segment index, source parameter, source side, and signed parameter scale.
Reversing a segment exchanges its endpoint positions and sides and negates
its odd-order derivatives. An interior joint uses the preceding segment
from the left and the following segment from the right. The outer ends use
their in-domain sides.

`GetKnots` returns the sorted distinct boundaries and active child knots
in composite parameters. It reflects knots inside a reversed segment
and applies an optional inclusive filter. Exact mapped knots retain their
source-side identity even when translation rounds the new knot coordinate.
When an interval's represented width changes during placement, the
derivative scale accounts for that change. A placement that collapses an
entire segment or merges two distinct knots raises `ArithmeticException`.

`MeasureGapAfter` measures the distance between the oriented endpoint
positions. `GetGapBefore` retrieves the optional stored value assigned to
that joint. `Append`, `Prepend`, and `WithSegment` return new composites.
Replacing a segment rebuilds the consecutive parameter intervals and clears
the preceding gap when the replacement changes the curve or its direction.
`Transform` maps each child in its original parameters and preserves the
parameter grid and stored gaps. `MeasureGapAfter` reports the actual
distance after a spatial transform. Direct evaluation, tessellation,
and generic Hermite fitting retain both sides of a position jump.

`GetProjectedLoopOrientation` resolves winding about a supplied normal
using up to three angular sampling passes. It follows each segment's
traversal and reports undetermined when the projected area is near zero.
The returned rectangle encloses the spatial samples' XY coordinates
through all passes.

`TryToBSplineCurve` converts compatible children and calls the
[spline join](curve-joining.md). The join applies its gap tolerance and
can snap small endpoint gaps. A segment conversion needs to preserve its
parameterization. Lines with finite segment domains, Hermite curves,
parabolas, and convertible spline representations meet that requirement.
An angle-parameterized circle retains its angular evaluation on the
composite. Full knot multiplicity remains available on the joined spline.

[Composite approximation and interval enclosures](composite-segments.md)
describe the segment-by-segment fitter and clipped control bounds.
[Composite assembly](composite-assembly.md) builds chains and loops from
unordered splines.

## Verification

The [fixed SolidCore observations](../../tests/Reference/composite_curve_operations.solidcore.json)
check projected winding and sample bounds, affine placement of both
segment senses, and the reassembled parameter domain after replacement.
TUnit also checks the mapped knot grid and one-sided derivatives of a
nested reversed chain under shear.

| Difference | Observed behavior |
| --- | --- |
| Direct evaluation | The native composite inherits base evaluators that return an error. Managed maps the parameter and side to a child. The probe uses native child evaluations as references. |
| Concatenated knots | Native `GetKnots` addresses the first child array at its count on the multi-segment path. The probe uses the child knot arrays and valid joined spline output for chains. In three reversed single-segment fixtures it observes raw native source knots, which the managed composite reflects into traversal order. |
| Internal full breaks | Native joins average the two positions into one shared control in two fixtures. Managed joins retain both one-sided positions. |
| Stored gaps after editing | Native resets all cached gaps on append. Managed clears only metadata for a changed joint, preserving earlier independent gaps. An unprovided gap uses null, and an open chain has no incoming gap at its first segment. |
| Mixed Hermite and spline chain | The native exact joining entry point expects B-spline children. Managed converts the Hermite segment to its exact cubic spline before joining. |

The replay also verifies 64 generated chains, nested reversal, overflow
and coarse-grid placement, both values at a rounded mapped knot, and
separate polylines at a composite gap. Upstream uses composites inside
geometry workflows such as offsetting. The pinned probe covers the base
representation in isolation. Existing TUnit mappings stay with their
upstream workflows.
