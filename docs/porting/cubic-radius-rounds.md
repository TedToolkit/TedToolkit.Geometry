# Spline radius laws on straight edges

`ExactRoundBuilder.TryCreateCubicRadiusRound` fits a rolling-ball envelope
between two intersecting planes. `CubicRadiusLaw` gives four positive Bézier
control radii along the sharp-edge interval. U measures the ball station and
V runs between the contact rails. The open patch ends on the touch circles at
the two endpoint stations.

For multiple spans, pass a `CubicBSplineRadiusLaw` to
`ExactRoundBuilder.TryCreateSplineRadiusRound`. The constructor takes positive
control radii and a clamped, expanded cubic knot vector. The knot interval is
mapped to the edge, preserving nonuniform span spacing. A simple interior knot
gives a continuous first derivative of the envelope. A double interior knot
preserves the common position and tangent plane while allowing the station
derivative to jump. `EvaluateWithDerivative` reports the radius and derivative
with respect to the fraction of the original sharp edge.

For a straight edge, the rails are piecewise cubic functions of the station. Each
touch section is a rational quadratic with those two rail points and one
control on the sharp edge. If `k` is the radius derivative and `d` is the dot
product of the inward support normals, the middle weight is
`sqrt((1 + d) / 2) / sqrt(1 + A k²)`, where `A = (1 − d) / (1 + d)`.
The middle control has sharp-edge coordinate `s + A r k`.

The builder fits the middle weight by cubic Hermite spans and retains the
polynomial control positions. For each span, the Bernstein coefficients of
`(1 + A k²) w_fit² − (1 + d)/2` enclose the residual with outward rounding.
A bound on the change in the section's weighted control gives a model-space
error estimate, with an allowance for coordinate roundoff. The builder
bisects spans until the bound satisfies the tolerance and the sections can
be shown to advance along the edge. The resulting rational surface keeps the
contact rails exact up to floating-point roundoff. The radius derivative is
refined from its own spline control net to preserve the slope on short spans.

Use `SplineRadiusLaw` for polynomial or rational laws of other degrees and
for cubic laws with weights. `TryCreateRadiusLawRound` builds the open envelope
and `TryRoundEdgeWithRadiusLaw` builds the rounded solid. The law takes an
expanded clamped knot vector, positive interior control radii, and optional
positive weights. Either or both endpoints may be zero for a solid round.
The open envelope fitter accepts continuous-slope laws, including
knots where the one-sided slopes agree. [Radius law corners](radius-law-corners.md)
describes the solid builder's separate treatment of slope discontinuities
between adjacent spline pieces.

For a rational radius `r = N / D`, the builder forms the velocity numerator
`K = N' D − N D'`. It uses a common denominator `D³` on the contact rails
and the middle control. This represents both contact rails and the tilted
section's middle-control position in the same rational surface. Only the
section weight is fitted. Its Bernstein residual is enclosed after clearing
`D⁴` from `(1 + A k²) w_fit² − (1 + d)/2`. The first and second derivative
control nets are refined separately to preserve horizontal and sloped portions
near closely spaced knots.

The `TryRoundEdge` overload taking `CubicRadiusLaw` and
`TryRoundEdgeWithSplineRadius` share end clipping with
`TryRoundEdgeWithRadiusLaw`. At a stationary endpoint the touch circle is already
in the cap plane. At a sloped endpoint the builder continues the adjacent
projective polynomial beyond the edge when the touch sections need to reach outside it,
then solves for the station where each section crosses the cap plane.
The planar spatial curve and its trim have matching knot intervals. For each
trim span, a Bernstein bound on the homogeneous surface composition checks
the distance between the lifted trim and the planar edge. The contact rails
are still shared with the planar sides at their original station parameters.

When exporting the fitted solid with `StepPartWriter`, set the body's
`DistanceUncertaintyMillimeters` to the modeling tolerance. The AP242
representation context carries it for trim validation during import.

The pinned native probe replays WR-646's `[6, 6, 1, 1]` law and its reverse, a
nonuniform law with simple and double knots, and a varying law with equal cap
radii. Two more cases exercise nonzero end slopes with a single cubic span and
with a nonuniform multi-span law. The rational cubic and quartic cases
exercise weighted controls and both end clips. All eight cases use the
native variable-radius fillet operation.
TUnit measures the fitted envelope against independently constructed touch
circles, checks the rail lifts and surface continuity, and independently
solves for the midpoints of the sloped cap intersections. It integrates
flux over the exact WR-646 touch circles to verify removed volume. It also
compares the native trimmed geometry, area, volume and welded mesh, and
verifies AP242 round trips. Independent envelope checks cover rational
linear and quadratic laws and nonuniform polynomial and rational quintic
laws. Separate regressions cover closely spaced knots and a mix of
stationary and nearly stationary endpoints. The native replays use the pinned
span-following fix.

General end-face intersections and variable-radius junctions between source
edges remain open.

## Tapers closing onto a vertex

`CubicRadiusLaw`, `CubicBSplineRadiusLaw`, and `SplineRadiusLaw` accept zero
at either or both endpoints. Polynomial and rational envelopes collapse onto
each existing endpoint with positive weights and a singular UV trim. At a positive end
the solver cuts the envelope with the end plane and shortens the two incident
straight edges. The planar sides and the new face share both contact rails.

This path accepts a closed planar solid with convex support polygons at the
selected edge. A positive end has a three-edge corner and a planar cap
perpendicular to the selected edge. The cap may be concave. Control hulls
check the contact rail clearance and the cut next to the cap corner. The
remaining face planes must clear the envelope within tolerance or touch it at
the tips. A zero-radius vertex can have mixed convexity. When both ends are
zero, the two contact rails share the original endpoints and both end faces
retain their original boundaries. The end-plane fit
encloses all three weighted control columns, including the transverse
components of both contact rails at an oblique angle. Tapered laws with
interior slope changes are covered by [radius law corners](radius-law-corners.md)
on rectangular solids.

The `spline-taper` fixture replays `taper_closing_to_a_point_rounds_the_wedge`
from the pinned SolidCore regression with the default and all-fixes kernels.
An additional replay uses nonuniform weights on the cubic law.
Its source is a wedge joined to a wall. The exported input is
[wedge_taper_source.stp](../../tests/Reference/Step/wedge_taper_source.stp).
Run the fixture with `TEDTOOLKIT_SPLINE_TAPER_SOURCE_PATH` set to a destination
to regenerate the source export. TUnit compares the two traversal directions,
native topology and measures, an independent touch-circle integral, the two
trim lifts along each rail, the AP242 round trip, and welded mesh closure.
Further cases cover an open rational quartic taper and a sloped rational cap
on an oblique edge.

The fixture also rounds a box edge with two zero-radius endpoints, using
polynomial and weighted cubic laws and linear and quadratic interior peaks.
TUnit compares both tips, the shared peak section and its two trim lifts, the
native topology and measures, independent volume integrals, AP242 closure,
and welded meshes. The cases exercise both edge orientations.
