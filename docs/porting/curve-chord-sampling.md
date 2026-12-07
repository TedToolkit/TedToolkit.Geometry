# Chord-length sampling

`BSplineCurve.SampleByChordLength` and `HomogeneousBSplineCurve.SampleByChordLength`
sample the full active domain or a directed parameter interval. The result
has `segmentCount + 1` `CurveSample3d` values, including both endpoints,
and a `RelativeChordError` value. The segment count must be at least two.
The error is the largest absolute
departure from the mean consecutive chord length divided by that mean.
If all chords are zero, the error is zero. The relative tolerance defaults
to `1e-3`.

The algorithm starts with equally spaced parameters. Each iteration
measures cumulative chord length and interpolates a new parameter layout
at equally spaced cumulative lengths. It stops when it reaches the tolerance,
the layout stops changing, or 50 iterations elapse. It returns the
lowest-error layout visited, with its measured error. Distances are scaled
before accumulation to handle unusually small or large geometry.

The same solve supplies either traversal direction. The lower endpoint
and interior parameters use right-hand values, and the upper endpoint
uses its left-hand value so a cut uses the geometry within the interval.
A point interval repeats one point. For a nonempty interval the sampler
preserves distinct representable parameters. An undefined sampled
projection or an insufficient parameter grid raises `ArithmeticException`.

## Verification

| Cases with different outcomes | Observed behavior |
| --- | --- |
| Reverse traversal across a plateau | Native chooses parameter `0.75` for the stationary point. Managed returns `0.25`, consistent with reversing its forward layout. The points agree. |
| Cubic line of length `1e-9` | Native stops below its absolute mean-length threshold and returns a relative residual of `1.3125`. Managed reaches the requested relative tolerance. |
| Odd chord count on a retracing quadratic | Positive chords cannot all be equal on this curve. Both layouts cluster near the ends at different parameters. The managed result reports a residual close to one. |
| Subinterval ending at a full positional break | Native evaluates the point beyond the cut. Managed uses the left-hand endpoint within the interval. |
| Pole on the sample grid | Native reports success with a nonfinite sample. Managed reports an undefined projection. |

The constant-curve layout also matches. Measured native coordinates have
roundoff below `1e-14`, and the managed constant chords are zero. Independent
checks cover equal angles on circles, equal Cartesian spacing on nonlinear
line parameterizations, a constrained parameter grid, and coordinate-distance
overflow. The replay verifies 64 generated layouts in both representations.
