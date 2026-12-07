# Curve tessellation

`CurveTessellation.Tessellate` samples a finite interval of an
`ICurve3d` in increasing parameter order. Each sample contains the
curve parameter, position, first derivative, and a flag marking a new
polyline. The output includes both requested endpoints. A point or a
constant curve yields one sample. A spline position break yields an
ending sample and a new polyline start at the same parameter. At a
continuous corner the shared sample carries the outgoing derivative.

The criteria in `CurveTessellationOptions` are independent. A zero value
disables its criterion.

| Option | Meaning |
| --- | --- |
| `ChordHeight` | Absolute distance in model units, tested using an endpoint Hermite approximation and interior samples. |
| `AngleRadians` | Maximum checked angle between tangents on the same segment, in radians. |
| `MaximumSegmentLength` | Maximum distance between successive points on one polyline. |
| `MinimumSegments` | Number of equal parameter intervals before adaptive refinement. |
| `SegmentBudget` | Maximum number of output segments. A zero budget selects 100,000. |

The tessellator halves a step that exceeds a criterion and grows a
step with margin. It places cuts at detected spline corners and
position breaks. Candidate checks sample each intersected knot interval.
Line sampling uses an even partition when the represented chords meet
the length limit. A candidate that exceeds a criterion at the parameter
resolution or budget limit raises `ArithmeticException`. These
sampled criteria approximate the continuous curve between vertices.
