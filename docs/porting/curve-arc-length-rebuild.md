# Arc-length rebuilding

`BSplineCurve.RebuildByArcLength` and `HomogeneousBSplineCurve.RebuildByArcLength`
return a clamped polynomial cubic on `[0, 1]`. The process applies
[section-wise arc-length reparameterization](curve-arc-parameterization.md),
takes [chord-spaced samples](curve-chord-sampling.md), then interpolates
their Cartesian positions at normalized cumulative chord lengths.

The first derivatives at the ends of the reparameterized source constrain
the cubic directly, with their magnitudes preserved. A closed source gives
the rebuilt curve coincident endpoints. Its start and end derivative
constraints are independent.

`segmentCount` counts the spaces between samples. Zero chooses the source
control point count, and an explicit count must be at least two. The chord
spacing tolerance defaults to `1e-3`, and the relative integration tolerance
defaults to `1e-8`. The result includes the measured `RelativeChordError`.
Stationary sections, undefined Cartesian projections, and numerically
singular sample layouts can raise `ArithmeticException`.

`MaximumMidpointDeviation` is the largest distance to the rebuilt curve
from the reparameterized source at the midpoint of each sampling interval.
It measures a finite set of points in one direction. Set
`measureDeviation: false` to skip those projections and receive a null
deviation with the same cubic.

## Verification

The largest paired point and first-derivative gaps are `8.32e-6` and
`4.20e-4`, both on inputs affected by the native wrapper's coarser arc-length
integration. The replay checks 10 midpoint-deviation measurements against
the corresponding corrected native measurements and an independent
managed nearest-point search. The maximum gap against the independent
search is `2.49e-14`. The replay also verifies 64 generated rebuilds using
both spline representations.
