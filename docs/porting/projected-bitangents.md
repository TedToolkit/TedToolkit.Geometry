# Projected bitangents

`BSplineCurve.FindProjectedBitangents` finds lines tangent to both
bounded B-spline traces in an orthogonal projection. Each result
contains the original spatial positions, parameters, and knot sides at
the witnesses. `Direction` is the unit vector from the first projected
point toward the second. `Residual` measures the larger of the two
perpendicular distances from a projected point to the tangent through
the other.

```csharp
var plane = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var tangents = first.FindProjectedBitangents(second, plane,
    distanceTolerance: 1e-8, interval: new ParameterInterval(0.25, 0.75));
```

Omitted intervals use the spline domains. A point-sized interval fixes a
parameter and includes both available sides at an interior knot. A span
that projects to a point has no tangent direction. At a projected
stationary point the first usable higher derivative gives the limiting
tangent line. The projected witness separation must exceed the
specified distance tolerance and the numerical roundoff floor.

For a straight projected span on the common line, the result includes
its whole parameter interval. When both contacts are intervals, their
parameters vary independently on the shared line. The reported witness
pair has distinct positions and supplies a direction even when the two
intervals contain coincident points.
