# Corners in spline radius laws

`ExactRoundBuilder.TryRoundEdgeWithRadiusStations` rounds one edge of a
rectangular solid. Supply an increasing sequence of `RadiusLawStation`
values in the edge's start-to-end order. Fractions run from zero to one
and the radius interpolates linearly between consecutive stations. The
interior station radii are positive and either endpoint may be zero.
`TryRoundEdgeWithRadiusLaw` also accepts clamped spline laws, including
degree-elevated linear pieces and continuously varying pieces separated by
slope jumps. `SplineRadiusLaw.CornerFractions` reports the slope
discontinuities found from the one-sided derivatives.

Each linear span has an exact cone or cylinder envelope. At a dip, where the
slope increases, the two touch circles expose a spherical zone between them.
`BSplineSurface.TryCreateSphericalZone` constructs the rational biquadratic
zone by inverting the common sphere into a plane. In the solid the spherical
zone shares both circular edges with the adjacent bands. Its two collapsed
pole trims terminate on the contact rails.

At a peak the two cones overlap. In local box coordinates, let `p` be
measured from the corner ball center and let `k` be the radius slope.
Set `B(k) = p.Z + k (p.X + p.Y + r)`. Each cone has equation
`|p|² − r² − B(k)² / (1 + k²) = 0`. On the visible intersection the two
normalized `B` terms have opposite signs. Their sum is the equation of the
shared cutting plane, whose intersection with either cone is the same
rational conic. For any band the axial run between its two cut sections
is checked along every generator. The two original box end faces remain
planar and the planar side faces share each band’s straight contact edges.
At a zero-radius endpoint the two rails terminate at the original box
vertex, where the round carries a singular UV trim. The positive-radius
peak still has one shared section between the bands.

For nonlinear laws the builder fits each smooth envelope separately and
retains its curved contact rails. At a dip the end sections still bound the
same kind of spherical zone. At a peak, matching the transverse parameter
places both sides on the same ray from the sharp edge. The builder solves
for equality of radial and axial position on that ray. It partitions the
intersection at crossed surface knots, then fits one spatial edge and two
parameter curves on the same intervals. Bernstein bounds enclose the lift
error on both surfaces. The resulting trims must stay ordered along each
band. A peak whose crossing cannot be resolved within tolerance or whose
trims overlap is refused.

The pinned SolidCore WR-685 probe checks the linear dip, its degree-elevated
and reversed form, the linear peak, and a law with both a dip and an
asymmetric peak. It also checks quadratic dips and peaks with both polynomial
and rational control data. TUnit compares the spherical zone control net,
corner parameters, topology counts, area, volume, and welded meshes. It
independently checks membership in the swept ball union and integrates the
removed volume for polynomial laws from the distance to the radius graph.
One peak test refines the input law to make each trim cross a surface knot.
The suite also checks shared rails and junctions, tangency, and AP242 round
trips. The native builds use the same set of fixes as WR-685.

Law corners on general supports and junctions between multiple source
edges remain open.
