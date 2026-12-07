# Directed curve-to-surface gaps

```csharp
var gap = curve.EstimateMaximumSurfaceGapTo(surface,
    sampledInterval: new ParameterInterval(0, 1),
    targetDomain: new Bounds2d(0.1, 0.1, 0.9, 0.9),
    options: new CurveGapSearchOptions(SampleCount: 17, StopAbove: 0.001));

double distance = gap.Distance;
Point2d uv = gap.ClosestTarget.Parameters;
bool exceeded = gap.ExceededLimit;
```

With an explicit count of at least two, the curve is sampled uniformly.
A point-sized curve interval uses one measurement. The default mode
combines a uniform grid with source knot sites and span midpoints,
checks both limits of an interior knot, and refines local peaks.
Refinement measures the nearest surface distance at each trial
parameter. The result is a numerical estimate.

`ReverseTraversal` reverses the ordered pass. That pass supplies the
previous UV as a preference when equally near surface parameters
exist. It still searches the whole rectangle. The first gap strictly
above `StopAbove` ends the search, including during refinement.
`SamplesEvaluated` includes any trial measurements.
