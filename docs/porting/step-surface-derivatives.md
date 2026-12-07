# STEP evaluation of revolved surfaces

`SurfaceOfRevolution3d` evaluates a full or partial turn about the Z axis of a `Frame3d`.
Its factories create cylinders, cones and frusta, spheres, and tori. Its
constructor revolves a `BSplineCurve` supplied in world coordinates. `StepDomain`
reports each surface's native coordinate units and bounds.

| Surface | U | V |
| --- | --- | --- |
| Cylinder, cone, or frustum | Sweep angle in degrees | Axial height in model units |
| Sphere | Longitude in degrees | Latitude in degrees |
| Torus | Sweep angle in degrees | Meridian angle in degrees |
| Spline revolution | Sweep angle in degrees | Generating spline parameter |

`EvaluateStepDerivatives` returns the point and fills a caller-owned span with
the requested mixed partials through total order three. The span follows the
same layout as the total-order overload of `BSplineSurface.EvaluateDerivatives`.
The angular partials already include the conversion to derivatives per degree.
At a profile knot, choose the V limit with `SplineKnotSide`. A domain endpoint
uses its in-domain profile limit.

```csharp
using TedToolkit.Geometry;

var cylinder = SurfaceOfRevolution3d.CreateCylinder(Frame3d.Identity, 10);
Span<Vector3d> partials = stackalloc Vector3d[9];
var point = cylinder.EvaluateStepDerivatives(30, 2, 3, partials);
var dv = partials[0];
var du = partials[3];

var uv = cylinder.ConvertStepToSpline(30, 2);
var spline = cylinder.ToBSplineSurface();
var samePoint = spline.Evaluate(uv.X, uv.Y);
var step = cylinder.ConvertSplineToStep(uv);

var sector = cylinder.WithStepDomain(new Bounds2d(300, -2, 430, 4));
var acrossSeam = sector.EvaluateStep(380, 2);
```

`WithStepDomain` returns a new surface and preserves the geometry law and
placement. The U bounds span at most one turn. Use unwrapped angles for a
region crossing the seam. A torus also accepts an unwrapped V interval.
The sphere V interval stays within the latitudes from −90 to 90 degrees.
Cylinder heights can be changed in either direction and cone heights stay
on the nonnegative-radius side of the apex. A spline generator can be
clipped inside its original domain. Derivatives at the new ends use the
interior one-sided limits, including when a cut falls at a profile knot.

The parameter conversion solves the rational quadratic arcs in each angular
direction. The two coordinate systems give the same position, and the
derivative units follow the evaluator used. The cylinder's spline U length
equals its swept arc length. The other swept forms use a unit U range. V
retains the generating spline parameter or axial height. A canonical sphere
or torus has a unit spline V range, and domain adjustment assigns its new STEP
V interval to the spline. Sphere poles and cone apex rows remain collapsed
when the control net is placed in a world frame.

The C# evaluator rejects parameters outside its reported domain, matching the
managed spline evaluation contract. The native evaluator normally clamps them.
The default cylinder height extent retains the native encoded bounds of
`-1234567` and `1234567`. The semi-angle `CreateCone` overload extends from
the apex to `1234567`. Its `reverseSplineV` option maps height `v` to spline V
`-v`. Exact spline conversion requires a generating spline
without a full interior break and with at least one control off the axis.

## Observed native differences

- For the reversed cone input in `my_test_analytic_surfaces`, native adjustment
  succeeds and reports the U endpoints as `90, 10`. The underlying native
  spline traverses `10` to `90`, while its surface-level point evaluator
  repeats the ten-degree endpoint at the midpoint. The managed STEP rectangle
  orders the bounds as `10` to `90` and agrees with the underlying spline.
- On the adjusted general revolution with U from `30` to `210` and V from
  `0.15` to `0.8`, the native conversion for STEP `(110, 0.4)` selects a
  spline point about `0.14` model units from the STEP point. The C# and
  native splines agree at the same spline coordinates. The managed angle
  conversion preserves the STEP point.
- The native inside-out semi-infinite cone reports nonnegative spline V
  bounds and converts a positive STEP height to negative V. The managed
  spline reports the corresponding negative V interval and accepts the
  converted value directly.

## Verification

One TUnit method ports the full upstream test. It checks the five original
fixtures against the captured positions and 45 partials, verifies higher
partials by central differences of lower partials, and checks both directions
of spline coordinate conversion. The cylinder check independently verifies
the derivative per degree and equivalence of the converted NURBS point.

The capture compiles the upstream test and its example against the pinned
native library and adds nine STEP domain adjustments. The replay checks eight
adjusted positions and 72 partials, compares the reversed cone's underlying
spline, and verifies the same-position property independently of the native
converter. All of these checks stay in the existing mapped TUnit method.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/EvaluateStepDerivativesTests/*'
```
