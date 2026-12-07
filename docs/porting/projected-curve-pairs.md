# Projected curve-pair minima

`BSplineCurve.FindProjectedMinima` finds the closest pairs on two
bounded splines after orthogonal projection onto the same plane. The
distance is measured in that plane. Each witness carries the original
parameters, evaluation sides, and spatial points.

```csharp
var projection = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var minima = first.FindProjectedMinima(second, projection,
    options: new CurvePairMinimumOptions(DistanceTolerance: 1e-5),
    interval: new ParameterInterval(0.25, 0.75));
```

Omitted intervals use the natural domains. A point-sized interval fixes
one parameter. The solver normalizes the plane normal. Changing the
plane origin does not change distances. `DistanceTolerance` is the
model-space distance band above the best minimum. It also expands an
explicit `DistanceLimit`. The search includes a floating-point allowance
at the scale of the projected control coordinates. `SingleResult`
returns the first minimum in the distance and parameter ordering.

A discrete minimum has one witness. A paired range gives the two
endpoint correspondences of a continuum. Between those endpoints the
correspondence follows the geometry and can be nonlinear in each
parameter. An independent range allows either parameter to vary within
its reported interval, for example when both projected traces are points.
Continuous minima between overlapping line traces, coincident
curves, and concentric circular spans are represented as ranges.
