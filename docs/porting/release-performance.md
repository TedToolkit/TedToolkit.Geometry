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
