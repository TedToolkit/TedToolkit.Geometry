# Directional curve offsets

`OffsetCurve3d` retains a source curve, a reference normal, a signed
distance, and a finite source interval. The offset position is
`C(u) + distance * normalize(C'(u) × normal)`. Positive distance
follows that cross product, which is the right side of a planar curve
viewed along the normal. The definition also applies to a spatial curve
whose tangent is independent of the reference normal.
Use [simple spline offsets](simple-offset.md) to fit the directional offset
or to infer a reference normal from a spline.

```csharp
var offset = new OffsetCurve3d(curve, new Vector3d(0, 0, 1), distance: -0.25);
var jet = offset.EvaluateJet(offset.DomainStart);
var reverse = offset.Reverse();
```

`Evaluate`, `EvaluateWithDerivative`, and `EvaluateDerivatives` compute
only the requested analytic orders. The derivative span supports orders
one through three. `EvaluateJet` can leave its third derivative empty when
a custom source supplies only enough information for the second. The
managed splines, analytic curves, composites, and nested offsets supply
higher source derivatives as needed.

At a stationary projected tangent, evaluation factors out the first
nonzero power of the tangent series and takes the requested one-sided
limit. At the domain ends the interior side applies. An interval with
no available nonzero projected direction cannot be evaluated for nonzero
distance. A zero distance evaluates the source directly.

`Trim` restricts the current parameterization. `Reverse` mirrors the
active interval and exchanges the one-sided limits, preserving the trace
and offset side. `WithDistance` keeps the parameter mapping. `GetKnots`
returns the active source knots in offset parameters, including the two
endpoints. [Spline fitting](curve-approximation.md) and
[tessellation](curve-tessellation.md) use those knots to retain both
positions where a corner produces a jump. `IsDegenerate` checks sampled
positions and width-scaled speeds using the native sample at fraction
`0.4567` between the endpoints.

[Untrimmed composite offsets](composite-offsets.md) use this evaluator to
create offset pieces and outside corner connections with source provenance.

## Verification

| Case | Observed behavior |
| --- | --- |
| Zero distance | Native point evaluation returns the source. Its jet evaluator continues into the offset calculation, with failures or spurious derivatives on parallel and constant sources. Managed applies the source's exact jet to the current parameterization. |
| Tiny nonzero distance | Native point evaluation treats a distance of `1e-14` as zero. Managed applies it in both evaluation paths. |
| Stationary projected tangent | Native probes a nearby parameter or adjusts the tangent. Managed computes the analytic endpoint and cusp limits, including their one-sided derivatives. |
| Corner and reversal | The native point evaluator chooses the source-right value, and the native jet keeps the incoming side flag on reversal. Managed point and jet agree for each requested side. Managed knots are clipped and mirrored. |
| Trim after reversal | The native interval replacement reanchors the reflection. Managed retains the existing parameter-to-source mapping inside the trim. |
| Nested offsets | The native inner evaluator supplies derivatives through order three. The outer third derivative requires order four from the inner offset. Managed computes it internally and agrees with the independent concentric rational solution. |

The replay also checks 64 generated circular offsets across binary scales,
one-sided fitting and tessellation, finite clips of rational sources with
projection poles, composite segments, and high-order stationary limits.
No enabled upstream `prog_test` entry isolates the offset evaluator.
The composite offset workflow in `my_test_cci_self` and the nested
geometry change-tracking workflow retain their upstream test mappings.
