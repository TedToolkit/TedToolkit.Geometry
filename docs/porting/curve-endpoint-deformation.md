# Curve endpoint deformation

`BSplineCurve.DeformEndpoints(start, end)` returns an edited spline on
the original active domain. Each `CurveEndpointTarget` can carry a
position, a direction in increasing parameter order, or both. An omitted
position keeps the endpoint in place. An omitted tangent keeps the spline's
tangent direction. The length of a supplied direction has no effect.

```csharp
var edited = curve.DeformEndpoints(
    start: new(Position: new Point3d(2, 1, 0)),
    end: new(TangentDirection: new Vector3d(1, 0, 0)));
```

The extension on `ICurve3d` also accepts line segments, circles, ellipses,
bounded conic arcs, and curves on surfaces. A segment with `AllowTangentToChange` at both
ends and no specified tangents follows the new straight chord. Other line
edits and conic edits use the corresponding exact spline representation
and its parameter domain. With no position or direction targets, the
operation returns the input.

The spline edit clamps exterior knots when needed, elevates to at least
cubic and to an odd degree, and places at least two interior knots in each
end region. It builds an auxiliary spline from the Cartesian translations
and rotations of the two sets of endpoint controls. Refinement brings its
control net to the same knot vector as the source. The method then adds
each displacement to its corresponding Cartesian control, keeping the
refined curve's rational weights. A specified direction at a stationary
endpoint throws `InvalidOperationException`.
