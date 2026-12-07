# Signed arc-length travel

`BSplineCurve.FindParameterAtArcLength(startParameter, distance, relativeTolerance)`
and the corresponding `HomogeneousBSplineCurve` method return a tuple
`(Parameter, PastEnd)`. Positive distance travels toward larger parameters.
Negative distance travels toward smaller parameters. Zero returns the start.
A request that exceeds the measured length available in its direction returns
the active boundary with `PastEnd` set. A request equal to the measured length
reaches the boundary without overrun. At the limit of numerical precision,
this comparison uses the computed length.

The traversal visits nonempty knot spans in the travel direction and excludes
positional jumps at full breaks. It uses compensated summation for consumed
lengths. A stationary span contributes zero. If the request reaches the first
end of a plateau exactly, it returns that parameter. The subsequent span uses
the appropriate one-sided geometry in the travel direction.

Within the last span the algorithm brackets the requested length and
subdivides to find a representable parameter. A signed homogeneous curve
can reach a finite distance on a regular prefix of a span containing a pole.
If the visited interval cannot be measured or no representable parameter
meets the requested tolerance, the operation throws `ArithmeticException`.
The measure is the same as in [homogeneous arc length](curve-homogeneous-length.md).

## Verification

| Cases with different results | Observed behavior |
| --- | --- |
| Travel `1.000000001` units with one unit available | The native tolerance accepts the boundary as an exact hit. The managed result flags overrun. |
| Zero travel from the interior of a constant curve | Native returns the end parameter. Managed returns the starting parameter. |
| Two requests at or across a positional break | Native reports overrun and returns an opposite boundary. Managed travel uses the requested one-sided spans and reaches the expected parameter. |

The replay checks 64 generated signed requests on refined parabolas in
both spline representations. The managed boundary checks include a curved
endpoint and the next larger distance, an interval with only two
representable parameters, a root near `1e-100`, a whole-span length that
exceeds the finite range, and regular prefixes that stop before a pole.
The original length and continuation probes also pass.
