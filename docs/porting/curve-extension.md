# Maximum-continuity curve extension and arc length

| SMLib operation | Managed API |
| --- | --- |
| `N_CrvExtendByParamDist` with `NL_CMAX` | `BSplineCurve.ExtendToParameter(parameter)` |
| `N_CrvExtendByDist` with `NL_CMAX` and `NL_ABSOLUTE` | `BSplineCurve.ExtendByDistance(distance, end, relativeTolerance)` |
| `N_CrvExtendByDist` with `NL_CMAX` and `NL_RELATIVE` | `BSplineCurve.ExtendByRelativeDistance(fraction, end, relativeTolerance)` |
| `N_CrvArcLength` over an active interval | `BSplineCurve.GetArcLength(interval, relativeTolerance)` |

The added span is the continuation of the polynomial or homogeneous
polynomial at the chosen end. The curve retains its original
parameterization and its existing interior knots, including a break
of multiplicity degree plus one. The extended side ends with a clamped
knot block. On a raw unclamped net the extension starts at the active
endpoint and replaces the exterior knots on that side.

The native implementation uses endpoint derivatives and removes the
temporary knots at the join. The managed implementation evaluates the
endpoint polynomial's blossom at the new knot tuples, using the
original de Boor denominators. This constructs the joined control
polygon directly. Power-of-two scaling keeps each coordinate and
the weights normalized during the recurrence. Continuation requires
finite Cartesian controls and finite positive weights.

Arc length integrates the norm of the first derivative separately
over each active knot span. The adaptive calculation reuses the
8- and 16-point Gauss–Legendre rules. The sum measures the pieces on
either side of a positional break. Distance extension uses arc length
to bracket and refine an exterior parameter, including when the
endpoint is stationary. Relative distance multiplies the length of the
source curve by the requested fraction. The default relative
tolerance is `1e-8`.

The pinned distance routine uses a short approximate iteration.
The C# solver works toward the requested tolerance, so the two
results can end at different parameters. A zero distance or the
original endpoint returns the source curve. Unreachable lengths,
unrepresentable controls and unmet numerical tolerances report
`ArithmeticException`.
