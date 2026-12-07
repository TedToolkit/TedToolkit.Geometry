# Parabolas and hyperbolas

`Parabola3d` and `Hyperbola3d` represent placed 3D conic arcs with explicit
STEP parameter intervals. Both implement `ICurve3d`. Their placements use
the XY planes of right-handed frames.

| Curve | Local coordinates at STEP parameter `t` | Default STEP interval |
| --- | --- | --- |
| Parabola | `(f * t², 2 * f * t)`, where `f` is the focal distance. The frame origin is the vertex. | `[-1111.111, 1111.111]`, the canonical native cutoff. |
| Hyperbola | `(a * cosh(t), b * sinh(t))`, where `a` and `b` are the transverse and conjugate semiaxes. The frame origin is the center. `t` is in hyperbolic radians. | `[-1, 1]`. |

`WithDomain` selects a section of the same conic. Parabolas clip the requested
section to the canonical cutoff. `Evaluate` and `EvaluateJet` clamp finite
parameters to the selected endpoints. The jet gives the derivatives of the
conic at the clamped parameter through third order. `Reverse` reverses the
frame's Y direction and negates and exchanges the endpoints. `Transform`
applies a finite nonzero uniform scale about the world origin, then a rigid
placement.

`GetParameterCandidate` recovers a STEP parameter from the point's local
Y coordinate without testing membership. `TryGetParameter` checks the full
world position against the result at the clamped candidate. It accepts a
distance up to `1e-12 * (1 + max(abs(x), abs(y), abs(z)))`, with the scale taken
from the evaluated point. A slightly rounded endpoint candidate can therefore
still recover that endpoint. Hyperbola inversion uses `Math.Asinh` to avoid
cancellation in the native logarithm formula near the negative tail.

```csharp
var branch = new Hyperbola3d(Frame3d.Identity, semiAxis: 2, semiImaginaryAxis: 3,
    domain: new ParameterInterval(-1, 2));
var jet = branch.EvaluateJet(0.5);
var spline = branch.ToBSplineCurve();
var onBranch = branch.TryGetParameter(jet.Position, out var parameter);
```

The quadratic spline has the conic's STEP domain endpoints and the original
orientation. For a parabola, the middle control is the intersection of the
endpoint tangents and its weight is one. The parabola retains its STEP
parameter at every point. For a hyperbola, the middle control in local
coordinates is the analytic midpoint divided by `cosh(halfWidth)`. Its
weight is `cosh(halfWidth)`, and the interior spline parameter changes
nonlinearly with the STEP parameter.

## Verification

The STEP jets matched in these fixtures. The largest spline position error
scaled by one plus the native position norm was `1.165e-10`, on the large
canonical parabola near its vertex. The maximum absolute candidate parameter
difference was `4.663e-14`. Native inversion classified five fixture endpoints
as exterior after rounding their candidates beyond the interval. The C# distance
check accepted all five at the corresponding interval endpoints.

The original aggregate test exercises global point solving for five analytic
curves. Its single TUnit method is documented with
[analytic point queries](analytic-point-queries.md).
The 2D conic projection and persistence have their own porting entries.
