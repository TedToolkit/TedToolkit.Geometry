# Guided lofts

`BSplineSurface.CreateLoftWithRails` interpolates ordered cross sections
and represents each supplied rail as a boundary isocurve. Supply the site
of each section in the rail parameter domain. Rails meet the section
endpoints at those sites within the given Cartesian tolerance.
`minimumRail` follows the start of each section and `maximumRail` follows
the end. With the default U loft axis, those rails are at the minimum and
maximum V parameters.

```csharp
var surface = BSplineSurface.CreateLoftWithRails(sections, sites,
    minimumRail: firstEdge, maximumRail: secondEdge);
var exactEdge = surface.CreateIsoCurveAtV(surface.DomainV.Start);
```

The surface representation supports continuous rails and sections with
one-sided derivatives at interior C0 joins.

## End continuity and simplification

```csharp
var startField = incoming.CreateHomogeneousCrossBoundaryDerivativeCurve(SurfaceBoundarySides.MaximumU);
var surfaceWithC1 = BSplineSurface.CreateLoftWithBoundaryContinuity(sections, sites,
    minimumRail: firstEdge, maximumRail: secondEdge, start: new(startField));
```

At a rail corner, the input field must have a compatible Cartesian
derivative or tangent direction. If the homogeneous weight derivative
differs, the fit can add a multiple of the section's homogeneous value
to the field. This matches the rail's weight rate and leaves the
Cartesian derivative unchanged. With no rails, an empty site sequence
uses the averaged chord-length parameterization.

## Blends between face boundaries

`Brep.AddBoundaryBlend` takes two face and edge pairs from the same
snapshot. The selected edges supply the exact longitudinal rails. The
blend samples transverse tangents and second derivatives from the
adjacent faces and builds quintic sections before skinning them along
the rails. Both rails are traversed in increasing edge parameter
order. `reverseEndTangent` selects the opposite transverse direction
at the finishing rail.

```csharp
var (result, blendFace) = source.AddBoundaryBlend(firstFace, firstEdge, secondFace, secondEdge);
```

The result adds a separate two-sided face and preserves the source
topology IDs. `BrepOperations.AddBoundaryBlend` takes and returns
portable records. Rails that coincide at a matching station, boundary
directions whose tangent-plane projection vanishes, and unrelated
face and edge IDs are refused. The box regression checks both tangent
directions and these refusals against the pinned SolidCore commit.
[TUnit replay](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/BoundaryBlendAndPeriodicSwungTests.cs)

`Brep.CreateBoundaryBlendSurface` also takes a second body and returns
the spline directly. `BrepOperations.CreateBoundaryBlendSurface` accepts
two portable bodies and returns a spline record. `BoundaryBlendOptions`
selects the ruled, G1, G2, or G3 mode, a cusp at either rail, the end
direction convention, and tangent factors at the first and last rail
stations. The factors interpolate linearly and multiply the local gap
between the rails. A zero first factor uses the support tangent lengths.
Automatic direction compares eleven sample pairs. The selected direction
controls the finishing tangent while the stations follow increasing
parameters on both rails.

The `BrepEdgeUseReference` overload selects a particular loop and trim,
which matters when a periodic face uses the same spatial edge twice.
Those occurrences can supply opposite directions into the face even
though their spatial rail is identical.

Ruled blends regularize irregular cubic and higher-degree rail knot
spans before building exact straight rulings along U. The derivative
modes build cubic, quintic, and septic sections along V using first,
second, and third directional derivatives, respectively. They retain
the exact rails as boundary isocurves.

## Edge blends with seam reports

`BrepOperations.BlendEdges` takes two portable body-edge selections.
Each side supplies its own G0 through G3 order and departure adjustment.
The builder samples evenly by arc length and reverses the second section
when both endpoint distances favor that correspondence. The result is
the blend sheet with its section definition and a continuity report for
each seam. The reports measure a temporary sewing of the sheet and both
supports, so the reported edge IDs belong to that sewn body.

## Verification

With independently weighted rails, the managed fit agrees with the
original section parameters within `1.12e-15`. The native fit differs
by up to `0.0535` at those parameters and agrees within `1.34e-15`
after applying its projective map. The replay checks 1,296 native surface
jets, 2,500 section points, 1,326 one-sided rail jets, and 425
cross-boundary derivatives. It also verifies
the native surface jets after raising one rail degree and adding knots
to that rail alone, and checks the affine weight product across multiple
transverse spans. The rational C1 variant varies the rail's weight scale
and the end field's weight rates. The largest Cartesian derivative
gap along that end is `7.16e-16`.

In the simplification case the managed surface moves at most `0.0415`
model units at sampled points relative to its exact fit, with an allowed
tolerance of `0.18`. Both rails retain their positions and derivatives.
The managed fit preserves both C1 end fields. The two simplifiers can
choose different control nets, and the largest sampled native-to-managed
gap across positions and first partials is `0.107`.
