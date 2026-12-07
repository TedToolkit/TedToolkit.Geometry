# Directed curve-pair minima

`BSplineCurve.FindDirectedMinima` finds the shortest projected
connectors parallel to a specified direction. The two witnesses lie on
the original splines. Their projected positions share the same
coordinate perpendicular to the direction. Connectors may point in
either direction or have zero length.

```csharp
var plane = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var minima = first.FindDirectedMinima(second, plane, new Vector3d(0, 1, 0),
    options: new CurvePairMinimumOptions(DistanceTolerance: 1e-6),
    interval: new ParameterInterval(0.2, 0.8));
```

The direction is projected and normalized. Omitted intervals use the
natural domains, and point-sized intervals fix their parameters.
`DistanceTolerance` retains minima within a distance band and expands
an explicit upper `DistanceLimit`. Alignment uses a numerical allowance
at the scale of the projected control coordinates. `SingleResult`
keeps the first minimum in distance and parameter order.

A discrete result reports one pair. A paired interval describes the
endpoint correspondences of a continuous minimum. The correspondence
may vary nonlinearly with parameter speed. A projected point span can
vary independently when the other witness stays at a fixed point or
also varies over a projected point span.
