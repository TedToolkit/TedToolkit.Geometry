# Directed curve gaps

`EstimateMaximumGapTo` samples a bounded curve and finds a closest point
on the bounded target for each sample. It returns the largest measured
distance and the corresponding positions, parameters, and evaluation
sides. The sampled curve and target have distinct roles. To measure both
directions, call the method in each direction.

```csharp
var gap = measuredCurve.EstimateMaximumGapTo(referenceCurve,
    sampledInterval: new ParameterInterval(2, 8),
    targetInterval: new ParameterInterval(0, 1),
    options: new CurveGapSearchOptions(SampleCount: 17, StopAbove: 0.001));

double sampleParameter = gap.SampleParameter;
double targetParameter = gap.ClosestTarget.Parameters.Min;
bool exceeded = gap.ExceededLimit;
```

- The default mode samples a uniform grid and the sample curve's interior
  knots and knot-span midpoints when available. At interior knots it checks
  both one-sided positions. It refines measured peaks within neighboring
  sample intervals. The result is an estimate whose resolution depends on
  the curve and the sampling.
- A positive sample count of at least two uses a uniform grid. An exact
  interior knot uses its right-hand position in this mode. A pair of
  single-span lines uses its endpoints, and a point-sized sample interval
  uses one evaluation. Comparing a curve to itself over the same interval
  uses the midpoint with identity parameter correspondence.
- `ReverseTraversal` visits the sample interval from its upper bound.
  `HasOrderReversal` reports decreasing target parameters during the
  ordered pass, with the target always directed from its lower bound.
  Near-tied target projections favor the parameter closest to the normalized
  traversal correspondence. An early exit reports the order seen so far.
- `StopAbove` returns the first actual distance strictly above the given
  value. `SamplesEvaluated` includes any evaluations used to refine peaks.

## Verification

Three fixtures characterize deliberate differences. Knot-aware sampling
finds a `0.7` peak in a narrow knot span that the native grid misses. At a
full-multiplicity knot, the managed traversal measures the left limit of
`1` and the native grid reaches `12/13`. On a two-branch target, the
bounded closest-point search measures `0.1` to the upper branch. The
native seeded search measures `0.9` to the lower branch. The native
direction flag expects decreasing target parameters when the sample is
reversed and can be unset on early exit. The managed result uses the same
increasing target convention for either sample direction.

The direct cases are differential probes. The native B-rep validation
workflow in `smTopoTest.cpp` retains its original TUnit mapping.
