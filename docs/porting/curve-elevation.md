# B-spline curve degree elevation

`BSplineCurve.ElevateDegree(targetDegree)` takes the desired final
degree. It returns the original instance when that degree is already
present and rejects a lower degree. A positive elevation retains the
original active interval and increases each retained knot multiplicity
by the degree increment. The point and derivative functions remain
the same on that interval. For an unclamped curve, the implementation
first clamps the active endpoints. A full-multiplicity interior break
keeps its two separate controls and one-sided evaluations.

The algorithm isolates each Bézier span with temporary knot insertions,
elevates it in homogeneous coordinates, and reconciles the span with the
preceding polygon to restore the required multiplicity of their shared
knot. Bézier elevation computes the same Bernstein weights as the
native elevation matrix. It generates the weights with ratios starting
at the largest term so large binomial coefficients and a dense matrix
are unnecessary. Homogeneous controls share the power-of-two coordinate
and weight normalization used by endpoint extension.

The pinned routine accepts clamped continuous control nets and degrees
through 17. C# also elevates raw unclamped nets, handles full breaks as
separate sections, and supports higher degrees subject to array capacity
and representable controls. A positive elevation rejects an
unrepresentable output with the same numerical exception contract used
for endpoint construction.

## Verification

The managed replay also checks 160 generated polynomial and rational nets
through source degree eight, including unclamped curves and full breaks.
Additional boundary cases check rational Bézier elevation from degree 60
to 256, common weight scales of `1e-300` and `1e300`, and separate large
and small Cartesian axes. Endpoint controls and rational weights are
retained exactly for clamped inputs. The sampled comparisons use
`3e-10 * (1 + max(abs(expected), abs(actual)))` per component.

The pinned suite exercises curve degree elevation through the curve
compatibility and higher-dimensional operations. These tests retain their
existing owners. Standalone curve elevation uses the native differential
probe.
