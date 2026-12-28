# Geometry Release performance notes

## Diagnosing a long test

Start with the per-case start and finish in the TUnit report. Split parameterized
cases by display name. Compare the same frozen binary and the same filter in
isolation, then record the number of other active tests. TUnit durations overlap.
Sum neither the slow-case times nor the full-suite times into a critical path
when the jobs overlap.

The filter for the two independent fillet cases is
`/*/*/IndependentFilletChainTests/*`. Keep the boss, both selection orders,
record conversion, topology, orientation, volume and material probes. Use a
separate results directory for each diagnostic replay. Check the complete
candidate file list and SHA-256 hashes before and after each replay. Only the
frozen runner and its receipt can certify a batch.

For a CPU-bound outlier, sample the active managed thread more than once.
Record the degree and control count as well as the operation. In 2E79, samples
from both ring trimming and independent chain rounding reached the same curvature
search during edge validation. The rational spline had degree six and 193
controls. The normalized curvature slope had 70 coefficients. Repeated
Bernstein root isolation dominated the samples. The low-degree span shortcut
does not cover that input.

When optimizing this path, compare against the pinned
`nurbs/b_spline_curve/p3.rs`. Keep the validation threshold and the
fallback search. Reuse only roots for an identical polynomial with the
same boundary convention. Recompute the domain map, side, radius and
endpoint exemptions for each caller. Check the de Casteljau multiply and
fused multiply-add order against the scalar implementation.

### Measured fillet replays

Use the same TUnit filter and Release runner on each candidate. The numbers
below are seconds reported for the two parameter values. The process runs
both values concurrently. Each run passed two out of two with its complete
file manifest checked before and after execution.

| Frozen Geometry | Tapered boss | Cylindrical boss | TUnit run | Concurrent work |
| --- | ---: | ---: | ---: | --- |
| 2E79 | 1,544.337 | 59.679 | 1,545.972 | Initial isolated replay, later overlapped compilation and both 2E80 checks |
| 2E80 | 192.708 | 177.560 | 193.259 | The old tapered case and receipt replay were active |
| 2E81 | 75.797 | 70.042 | 76.260 | The 2E81 receipt was being prepared |
| 2E85 | 74.076 | 67.503 | 74.596 | Fresh frozen process after the suite and receipt replay |

In the earlier 2E77 unfiltered run, 301 cases lasted longer than five
minutes. The same two cases took 4,252.572 and 370.262 seconds. Treat that
run as a concurrency observation. For before/after comparisons, use the
two-case rows. The tapered case took 95.1% less time from 2E79 to 2E81.
The cylindrical case took 10.36 seconds longer. Recheck both after changing
the scheduler or the solver.

The 2E80 candidate reused identical slope roots and evaluated independent
Bernstein coefficients in vector lanes. Wave 2E81 added the pinned
`enclosed_bounds` check. It tries 1, 2, 4 and 8 subdivisions per span.
A bound must clear the same regularity goal over every span. Failure to
prove it keeps the original minimum search, including cusp and degree-limit
handling. The six-degree, 193-control regression exercises this proof.

Wave 2E85 ran after the other test processes and receipt replay finished.
Its two cases passed. The runner took 74.596 seconds and the command took
76.127 seconds. The order with the cone took 74.076 seconds, about 20.8
times as fast as 2E79. The cylinder took 67.503 seconds, 7.824 seconds
more than the original. Preserve that control when measuring changes
to the new slowest operation.

### Cylinder under contention

Replay the `False` argument row of `IndependentFilletChainTests` by its
TUnit UID. The companion row changes the selection order. The 2E84
full report shows about 100 tests active on average during this 1,043.368 s
case. At dispatch there were 49. The tapered row averaged about 102 active tests and started with 52.
The report includes queueing after dispatch and competition for CPU.

| Cylinder only | 2E79 seconds | 2E85 seconds |
| --- | ---: | ---: |
| A with managed sampling | 68.030 | 74.694 |
| B, old then new | 84.008 | 83.918 |
| C, new then old | 64.277 | 62.676 |

The two unprofiled pairs change by less than 1.7 s each. Keep both pairs
when estimating the effect of the earlier curvature edit. The isolated
measurements do not reproduce the 673 s full-run increase. On 2E85, twelve of
fourteen active stack samples reached curve intersection refinement, often
through face UV classification. This work runs for the analytic cylinder
when the kernel checks its intersection traces. The inner solve repeatedly samples two curve spans.

The pair solver now prepares the normalized control rows through order two
once per small single-span hull. Each new parameter still evaluates the
basis and the point. Multi-span curves and degrees above 16 use the ordinary
derivative path. Compare the exact point and both derivatives for rational
lines, a weighted arc, a translated cubic, repeated probes and knot endpoints.
Read [PairJetParityTests](../../tests/TedToolkit.Geometry.Tests/PairJetParityTests.cs)
before reusing a prepared row. Avoid cross-solve caches and preserve the
source-side position used for hit acceptance.

Immediately before the integration run, the same UID ran on 2E86, 2E85
and 2E86 again. Each replay started a fresh process and checked all 999
frozen files before and after. Host load ranged from 75% to 82%.

| Frozen build | Case seconds | Sampled process CPU seconds | Mean host load |
| --- | ---: | ---: | ---: |
| 2E86 B | 34.118 | 44.438 | 80.6% |
| 2E85 D | 49.765 | 56.797 | 81.4% |
| 2E86 C | 34.293 | 39.781 | 75.1% |

The mean of the two changed rows was 34.205 s, 31.3% below the
interleaved control. The sampled process CPU average fell by 25.9%.
CPU includes test host startup and other worker threads. With all 373
grouped cases running, 2E88 took 68.747 s for the cylinder and 72.503 s
for the taper. Quote the group size with each timing.

### Curved setback controls

Use the two methods below on the baseline and changed candidates. The
second method includes a fast rail-crossing refusal and a concave-fill
witness. The two expensive rows exercise different STEP and record replays.

```text
/*/*/SetbackCornerTests/(Should_insert_the_conical_setback_across_the_native_frustum_seam|Should_report_the_native_curved_setback_short_limit)
```

For each patch the sector scan can certify a family of directions at once.
When the solution moves, the stored margin must pay for the accumulated
drift, the range of coefficient magnitudes and rounding. A failed proof
resumes the original row scan. Keep exact slack bits, slot order, changed
selection masks, overflow, concavity and the short-limit refusal in the
control group. Check the active solver as well as the row generator. The remaining
conical tail still reached the active-set quadratic program after the row
proofs were in place.

| Frozen Release row | 2E85 seconds | 2E86 seconds | Reduction |
| --- | ---: | ---: | ---: |
| Concave fill | 2,377.990 | 1,314.495 | 44.7% |
| Frustum seam | 2,199.045 | 2,090.147 | 5.0% |
| Crossing rails | 0.428 | 0.782 | +0.354 s elapsed |
| Runner wall time for all three | 2,380.961 | 2,093.760 | 12.1% |

The baseline started at 13:42:43 and the changed replay at 13:52:13
on the same host. They overlapped one another and other grouped work.
These are paired diagnostic runs under load. Keep a margin on small
differences, particularly for the seam and the subsecond control. The
[sector parity tests](../../tests/TedToolkit.Geometry.Tests/SetbackCurvedPerformanceParityTests.cs)
also compare the exact slots and slack bits with ordinary row materialization.

### Remaining curved work

One 2E86 control still spends most of its elapsed time in the frustum replay.
When profiling the next batch, distinguish violating-row discovery in
[SetbackSectorRows](../../src/TedToolkit.Geometry/SetbackSectorRows.cs) from
repeated scans of admitted rows in
[SetbackQuadraticProgram](../../src/TedToolkit.Geometry/SetbackQuadraticProgram.cs).
Both can appear as `Solve` after inlining. Capture the phase before attributing
the whole elapsed time to row construction. Compare the pinned
`blend/blend_setback/qp.rs::scan_rows` with the per-step scan. Preserve
increasing summation order within each row, the first minimum on a tie, the
rounding allowance and the short final group.

In the [frustum exchange test](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/SetbackCornerTests.ConicalInsertion.cs)
a readback, a measurement and a tessellation can each reconstruct the same
corner graph. Count those constructions separately. The three callers
exercise different public paths. Preserve the import check on every
round trip, including a separately deserialized record and a changed
tolerance.

### Choosing a verification scope

Keep a single class group per source-changing candidate. Start with callers
and regression witnesses, add the shared solver tests and pass the prior
receipt to [the Release runner](../../build/run-release-batch.ps1).
A nonempty recheck list expands the next group to the affected classes.
Read the current targeted state before looking at the recheck count.
2E86 recorded zero unresolved full-suite cases while its targeted lane
failed twice. Its successor exercised both orientations and the 95-slot
plate along with the previous history failure.

The integration switch is for the cumulative checkpoint. Leave the full
lane as `NotRun` on intermediate candidates. Reuse the exact frozen files
on the integration candidate and schedule its one unfiltered run after
diagnostic work. The runner refuses another attempt in the same results
directory. Archive the targeted receipt before integration when the two
states will be compared. Report build, runner, manifest and historical
receipt replay times separately. On a busy host, 2E87 spent 4m 01s in the
targeted runner and 17m 18s from promotion through receipt. The elapsed
difference includes the build and replay of 109 receipts.

## Timing a migration batch

- Start a new source-changing Release build after independent review. Update
  promoted file timestamps and compare hashes. Freeze once for the combined
  filter. Include previous pending identities and check the current receipt.
- Record compile, freeze and verification, targeted execution, receipt replay
  and full-suite times separately. For Sketch, compare its Geometry DLL hash
  with the frozen Geometry candidate before reporting results.
- Compare receipt readers on the same input history. Compare all three output
  hashes. Include mixed outcomes, pending failures and changed evidence.
  Historical evidence must still pass its hashes. Use the complete case reader
  whenever rechecks exist or the all-pass summary cannot be established.
- Count closed behavior rows per equal elapsed window. Keep audits, historical
  source references and unchanged replays out of that numerator. Mark the
  candidate and scope of the last unfiltered run. Keep at most one full suite
  in progress and use the newest cumulative frozen candidate for the next slot.

## Comparing source-changing batches

Use the first sixty minutes from the first Release build in each group of
waves. Count a batch once when its affected Release tests and receipt have
both succeeded. Compare the earlier test assembly hashes to exclude replays.

| Window | Source-changing attempts | Successful groups | Passing grouped cases on the successful candidates |
| --- | ---: | --- | ---: |
| From 2E78 | 2 | 2E78 and 2E79 | 195 + 264 |
| From 2E80 | 5 | 2E82 and 2E84 | 239 + 233 |

Both windows delivered two green groups. The two runs in each group share tests.
Four formerly partial geometric decisions were verified in the second window.
The 2E84 build-to-receipt time was 320.560 seconds. Of that, 64.821 seconds
were compilation and 103.772 seconds were the test runner. Promotion, file
freezing, SHA checks and replay of 106 batches account for the rest.

Before the next expensive build, run the uncertain public operation against
the preceding frozen assembly. Keep the first refusal in the evidence. For the thin-body
row, exercise the cone cut, box cavity and tube cut before comparing their
rotated measurements. Check spline fixture dimensions (`p + count + 1`
knots), check that the UV endpoints actually differ, and derive the expected
station of a polynomial minimum. These three fixture mistakes and the missing
cavity case consumed three failed batch slots in this window.

### Cumulative integration measurement

The following times use the frozen Geometry runner from launch through
process exit. Both runs used Release, no class filter and the same TUnit
concurrency settings. The frozen manifests passed before and after testing.
The 2E84 baseline includes one failure. The 2E88 job started after the
diagnostic replays, grouped runner and Sketch had finished.

| Measurement | 2E84 | 2E88 | Change |
| --- | ---: | ---: | ---: |
| Geometry tests passed / run | 19,582/19,583 | 19,618/19,618 | 35 more tests |
| Runner elapsed | 1:13:36.697 | 0:42:39.933 | 42.0% |
| Cylinder | 1,043.368 s | 476.447 s | 54.3% |
| Tapered boss | 1,241.558 s | 346.264 s | 72.1% |
| Concave fill | 2,779.284 s | 1,661.596 s | 40.2% |
| Frustum seam | 2,938.704 s | 1,667.473 s | 43.3% |
| Longer archived rollover retry | 3,465.109 s | 2,028.944 s | 41.4% |
| Cases lasting at least five minutes | 224 | 167 | 57 fewer |

The timer saved 1,856.763 seconds, about 30m 57s. The summed durations
fell from 85.937 to 50.615 hours. Peak overlap was 112 on both runs.
For the cylinder the overlap averaged 99.91 and 95.78 active rows.
Integrate the number of open test intervals between successive start and
end events and divide by the time for the argument row. Count the row
itself and keep the timestamp resolution of the JSON.

Only the concave-fill retry and frustum seam remained by 37m 19s.
At 37m 43s the first stack was searching the growth limit. The second
was rebuilding the corner for a measurement after exchange. Both reached
`SetbackCurvedGraph.Create`. The two archived rollover rows have the
largest individual durations. They were already in progress earlier in
the run. Rank the finish times when choosing which job delays completion.

A shared host, test order and the 35 extra cases all affect the comparison.
Report the observed 42.0% for these two runs. Use the dedicated replay
tables above to estimate local effects. A grouped pass, its receipt, and
a full Release pass each answer a different question.

### Full-suite contention

The 2E77 report contains 301 cases lasting more than five minutes. Together
they account for 77.64% of the summed case durations. The 24 crossing-seam
cylinder cases in `NativeCylinderNotchCrossSeamBlendTests` alone accounted for
32,581 summed seconds. Use grouped CPU sampling to check which proofs they
actually share before optimizing individual examples.

At 13m 46s into the 2E84 run, one sample found 29 threads with live kernel
frames. Sixteen were in `LiftGapSearch` and four in LU factorization. The
two-order fillet replay had moved from the curvature search to curve
intersection. These are instantaneous samples. The full run had 112
simultaneous cases, and the machine accumulated about eight CPU
seconds per wall second early in the run. Track isolated and unfiltered measurements separately when testing spline validation.

The 2E84 replay includes the closed-box order failure.
The earlier and later full-suite groups below differ by 152 cases. The
timings include the concurrent cases. The long tapered replay finished
while many other classes were still active.

| Release report | Geometry cases | Tapered | Cylindrical | Suite elapsed | Five minutes or more |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2E77 | 19,431 | 4,252.572 s | 370.262 s | 4,509.396 s | 301 |
| 2E84 | 19,583 | 1,241.558 s | 1,043.368 s | 4,416.697 s | 224 |

2E84 had one order failure in the closed-box shell replay. Wave
2E85 passed that same case and cleared its receipt entry. The tapered case dropped 70.8% under
full concurrency. The cylinder took 673.107 seconds longer, and the entire run
was 92.7 seconds shorter. Summed case durations fell from 108.23 to 85.94
hours. Their overlap makes that a workload indicator. Only the wall times
above answer how long it took to get a result.

At 68m 39s the last two active stacks were
`SetbackCornerTests.CheckClosedSetbackExchange` and
`CheckPortableConcaveFillRetry`. Both were building `SetbackCurvedGraph`.
For the next comparison use the concave-fill witness, the two cylinder
retry controls and the surface-gap group. Check cancellation and refusal
at the existing boundaries. Keep one full-suite run on the newest
cumulative candidate.

The final 2E85 targeted batch ran all 280 cases in 107.517 seconds. Both
orders of the original fillet case passed alongside the Boolean repairs.
The tapered witness took 103.470 seconds and the cylinder took 90.807.
The integration control is the argument row
`history-shell-box-closed, -1, False` in `OffsetHistoryTests`. Replay the
entire class and preserve the original per-vertex serialized comparison.
An otherwise valid solid with reordered vertices can break downstream
history. Before introducing a geometry shortcut, compare the ordinary
and history-producing entries on the previous and changed candidates.
