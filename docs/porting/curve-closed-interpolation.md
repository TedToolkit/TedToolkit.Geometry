# Closed B-spline interpolation and higher derivatives

`BSplineCurve.InterpolateClosed` fits ordered points on a closed
clamped polynomial B-spline with domain `[0, 1]`. The first point
can appear once at the beginning or also as the final sample. When
it appears only at the beginning, the factory appends it to close the
data set. Uniform, chord-length and centripetal spacing determine the
sample parameters, including the closing segment.

The two seam endpoints are evaluated separately. The interpolant uses
a clamped knot vector, and ordinary evaluation takes parameters on its
closed interval. A matched seam derivative order is independent of the
knot layout used by periodic splines.

## Verification

The component thresholds are `3e-14` for sample parameters,
`2e-11` for control nets and `2e-8` for derivative observations,
scaled by `max(1, abs(native), abs(managed))`. The largest observed
scaled difference was `2.628e-11`. The native closed fit accepts
supplied fifth-order derivatives for a sextic. Its estimated branch
stops at the native derivative evaluation limit of four. The replay
verifies the rejection and the managed sextic fit with estimated
fifth-order seam continuity.

Independent checks cover 144 generated closed interpolants,
an analytical rational line through order 32, a rational constant
with large common weight scale, and the cubic derivative chain
rule on domains with widths from `1e-100` to `1e100`. Direct
regression coverage uses the native probe and preserves the existing
one-to-one TUnit mapping.
