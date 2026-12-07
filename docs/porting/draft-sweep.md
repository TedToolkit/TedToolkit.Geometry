# Draft sweeps

`BrepPrimitives.CreateDraftSweep` sweeps a connected chain of bounded spline curves
along a reference normal. The sign of the height selects the direction of travel.
The signed draft angle selects the offset side relative to the oriented chain.
The offset distance is `abs(height) * tan(abs(draftDegrees) * pi / 180)`.
The normal can be supplied explicitly. Inferred normals near either Z axis snap to
that signed axis, as in the pinned kernel.

The algorithm splits geometric tangent discontinuities and builds a composite chain.
It offsets the profile, trims intersections, and pairs each retained segment with its
source. Linear extensions and circular fillets at outside corners pair with the
source vertex, which becomes a singular trim on the ruled wall. The compatible spline
sections define each wall. Shared rails and section edges participate in the B-rep
incidence directly. Either closed planar end can be capped. Open profiles produce
sheet geometry.

```csharp
using TedToolkit.Geometry;

var profile = new Circle3d(Frame3d.Identity, 5).ToBSplineCurve();
var frustum = BrepPrimitives.CreateDraftSweep([profile], height: 10, draftDegrees: 10,
    caps: SweepEndCaps.Both);
```
