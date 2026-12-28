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
