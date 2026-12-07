# Drop a spatial curve onto a spline surface

`BSplineSurface.DropCurve` returns projections that span the entire
requested source interval. `DropAndTrimCurve` returns the projected
pieces inside the supplied UV rectangle in source parameter order.
Each result contains a UV spline, its composed `CurveOnSurface`, and
two sampled metrics in model units. The drop distance measures the
separation from the source to the traced surface point. The deviation
measures the distance from the source to the normal line through the
fitted surface point at the same parameter.

```csharp
var pieces = surface.DropAndTrimCurve(spatialCurve, tolerance: 0.001, surfaceDomain: uvBounds);
foreach (var piece in pieces)
{
    var trace = piece.Trace;
    var start = trace.EvaluateUv(trace.DomainStart);
    var position = trace.Evaluate(trace.DomainStart);
}
```

The boundary search intersects the source curve with the normal lines
of the four isoparametric edges. It adds isolated crossings to the
source partition before continuation, including when a complete entry
and exit occur between ordinary trace samples. On a rational edge with
constant weight and constant transverse weight derivative, the tangent
bounds retain cancellation between the derivative numerator and the
weight term. This tightens the bounds for an oblique approach to a
cylinder seam.

On edges with a constant normal, parallel projected spline intersection
returns both isolated points and overlap ranges. Spatial overlaps of a
curved edge also give paired range endpoints. For varying normals the
solver can verify affine, fractional-linear, and monotone rational
correspondence over rational Bézier spans. For higher degrees, it
interpolates a rational map from unambiguous paired normal roots. It
composes the boundary and its inward row with the candidate map in
homogeneous coordinates and checks both tangential equations coefficient
by coefficient. It uses the verified correspondence and its derivative
during continuation.

The solver can also verify an implicit correspondence when the
cross-boundary equation vanishes throughout a span pair or follows from
the along-edge equation. The latter case uses the source endpoint chord
to eliminate the two tangent components and checks the resulting
Bernstein net for zero. Both cases require a regular boundary normal and
a unique, bracketed root of the along-edge equation for each source parameter.
When the raw equation fails the monotonicity test, the solver divides it
by the strictly signed chord projection and bounds the quotient derivative
using Bernstein products. The normalization preserves the roots and
allows the solver to certify a variable common factor.
When the chord cannot eliminate the cross-boundary equation, the solver
can use the first pseudo-remainder of the two tangential polynomials
as a common factor candidate. The source coordinate stays in Bernstein
form during the edge-coordinate power conversion. Acceptance requires
reconstructing both original equations coefficient by coefficient,
a nonzero along-edge cofactor, and a signed slope that dominates the
reconstruction error. The original along-edge equation then still
provides a unique bracketed root for continuation.
When the first remainder contains additional factors, a second path
solves the cofactor identity `F B = G A` directly in the tensor
Bernstein basis. It checks possible degrees at a source endpoint first,
then solves the bivariate coefficient system and recovers a shared
factor against both original equations. The same sign, reconstruction,
and slope checks govern acceptance.
[Bivariate Bernstein common-factor computation](https://eprints.whiterose.ac.uk/id/eprint/173165/)

When the along-edge cofactor changes sign, the verifier can exchange the
equations. A signed transverse cofactor and a bracketed common factor
certify a unique transverse root even when the along-edge equation has
additional stationary points. On source subdivisions, Bernstein bounds
enclose the transverse root and determine the sign of the along-edge
derivative in that enclosure. Continuation bisects the transverse
equation and uses the derivative sign to keep the minimum branch.

When both cofactors change sign, the verifier tries a constant linear
combination whose cofactor has strictly positive Bernstein coefficients.
Each coefficient imposes a linear constraint on the two weights. Both
original equations still have to reconstruct from the common factor.
The slope bound includes their combined reconstruction error, and the
continuation evaluates the verified combination in the original
parameter chart. The along-edge derivative near the root still
classifies the branch.

The first noncollapsed inward control row describes the limiting
tangent directions. Coplanar directions give the pole a common normal
line. Otherwise they define a family of normal lines through the pole.
The search finds isolated contacts of the source with these lines
before fitting. At a smooth offset contact, the one-sided UV direction
accounts for both the source tangent and the curvature along the
normal gap. When a spatial point projects to the pole along its common
normal, the whole-interval operation returns the oriented collapsed edge.

For a ruled patch with several collapsed rows, the point solve uses the
fraction of the ray from the pole to the opposite edge. This radial
coordinate removes the vanishing radial derivative from the point
solve near the pole. The method maps the resulting fraction back to
the original parameter, using an inverse power for a polynomial with
one noncollapsed row. Bisection covers the monotone rational map and
polynomial maps with increasing proportional control rows. The fit,
boundary contacts, and returned UVs use the original patch. At the pole,
the leading radial and along-row directions give the limiting normal.

On patches with curved radial sections, the solver seeds the radial
parameter from an isocurve on the original surface and refines both UV
coordinates. Each normal equation uses a unit tangent so a short
surface derivative near the pole cannot by itself make the residual
look converged. If the surface control hull is on the inward side of
the plane through the pole for every direction in a source span's
control hull, the closest point over that span stays at the pole.
Trim can then discard the outside span before solving its regular
neighbor. A one-sided offset trace extrapolates the free coordinate
against radial displacement to recover the UV limit, including when
rotation of the normal changes the source tangent.

```csharp
var branches = surface.DropCurve(spatialCurve, SurfaceCurveDropBranchSelection.AllClosest,
    tolerance: 1e-5, keepDistant: false);
```

Coupled implicit correspondences with multiple common roots, a
stationary derivative on the common branch, or no certifiable
transverse or along-edge bracket remain open. Higher-degree map recovery also
requires unambiguous interior normal samples and a positive-weight
representation with ordered controls.
The pinned native trimmed tracer can omit a distant branch when both
source endpoints are outside the UV bounds. The managed regular search
can return that branch when it detects the projected crossings.
