# Mixed surface derivatives

```csharp
Span<Vector3d> partials = stackalloc Vector3d[5];
var point = surface.EvaluateDerivatives(u, v, 2, partials,
    SplineKnotSide.Left, SplineKnotSide.Right);
var dv = partials[0];
var dvv = partials[1];
var du = partials[2];
var duv = partials[3];
var duu = partials[4];
```

## SolidCore total-order derivatives

`PlanarSurface3d` and `PlacedRevolutionSurface3d` use the same packed layout
for total orders zero through four. The placed revolution differentiates the
profile in its original parameter and the rotation in radians. It preserves
the authored U/V order and applies the affine placement to each derivative.
Use `profileSide` to select a limit at an interior profile knot.

`TryEvaluateParameterLineJet` returns the point and the first three
derivatives along `(u, v) + t * direction` on an open spline. At a domain
endpoint it uses the interior span, even for an outward direction. At an
interior knot, supply the side for each affected axis to choose a span.
The query returns false for a closed evaluator or a zero evaluated weight.

`SplineKnots.EvaluateLocalBasisDerivatives` returns the value and derivatives
of an individual basis function from its local support knots. Its side
argument controls the one-sided value at both boundaries of the support.
Orders above the degree are zero.

The pinned [Rust capture](../../tests/Reference/SolidCore/src/plan_basis_and_partials.rs)
and [surface tests](../../tests/TedToolkit.Geometry.Tests/SurfacePlanPartialsTests.cs)
compare every partial through order four, including a periodic rational
spline and an affine-placed revolution in either axis order. The
[basis tests](../../tests/TedToolkit.Geometry.Tests/LocalBasisPlanTests.cs)
compare local and active basis jets at repeated knots and support boundaries.

## Periodic spline surface evaluation

`PeriodicSplineSurface3d` accepts a Cartesian or homogeneous spline.
It wraps each axis whose active knot interval is clamped and whose
endpoint control rows and weights match. Positions, partials through
total order four, and directional pole queries all use the wrapped
coordinates. Each seam endpoint keeps its own one-sided derivatives,
including when the parameter falls just beyond that endpoint due to
rounding. `WithPeriodicAxes` supplies authored seam information and
overrides inferred axes in evaluation and projection.

`SurfaceProjector` returns the representative inside the active interval.
SolidCore can return the equivalent parameter in the period nearest the
hint. The regression compares both representatives and the spatial
point. `SurfaceConverter.ToRecord` writes the underlying control net,
from which a reader can infer the periods. Callers supply any authored
axis override again when creating an evaluator from the record.

[TUnit periodic evaluation tests](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/PeriodicEvaluationTests.cs)
replay the pinned Rust rounded-square ring, nonmatching rows and weights,
unclamped endpoints, and seam projection. SMLib v1.0.2
evaluates the same polynomial and signed rational nets at the wrapped
parameters. Both capture the position and all fourteen partials through
order four. Managed checks include independent periods on two axes and
the exact linear height of the signed rational ring.

Open axes are bounded by default. `WithBoundaryContinuation` opts
in to evaluating positions and first partials on the continuation of the
nearest active knot span. The continuation keeps its rational quotient
and fails at zero evaluated weight. Higher-order queries use the
original interval, snapping excursions within `1e-9` times the largest
of one, the interval width, and the absolute endpoint values. The B-rep
trim point evaluator reuses the continuation when a UV lies outside its
support.

The endpoint roundoff and unclamped continuation cases are compared
against pinned Rust. SMLib v1.0.2's low-level `N_SrfDerivs` continues the
same rational cylinder outside its range. Its public
`SmBSplineSurface.Evaluate` clamps those queries to the boundary, which
the same fixture records.
