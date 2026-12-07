# B-spline curve splitting

| SMLib operation | Managed API |
| --- | --- |
| Raw NLib curve construction with full interior multiplicity | `BSplineCurve.FromControlNet` |
| `N_CrvSplit` | `BSplineCurve.Split(parameter, snapTolerance)` |
| One-sided point evaluation at a break | `Evaluate(parameter, SplineKnotSide)` |

`FromControlNet` accepts unclamped ends and an interior knot of
multiplicity `degree + 1`. At such a knot the two positions and derivatives
are evaluated independently. Point and derivative evaluation use the
right-hand span by default. The overloads with `SplineKnotSide` choose
either side. A curve endpoint always uses the in-domain span.

`Split` returns two curves of the same degree with domains
`[DomainStart, split]` and `[split, DomainEnd]`. Both pieces have a
clamped end at the split and keep their original parameterization. For a
regular knot or a new parameter, the refinement recurrence raises the
multiplicity to the degree and the two polygons share the resulting
endpoint. At a full-multiplicity break the polygons have no shared
control. Each piece keeps its own endpoint and any other breaks that
fall in its domain.

Splits require a parameter strictly inside the active domain. The default
uses the supplied parameter exactly. An explicit positive
`snapTolerance` chooses the first active knot strictly within that
distance. A snap to an active endpoint is rejected. Set
`snapTolerance` to `(DomainEnd - DomainStart) * 1e-6` to use the pinned
SMLib snapping policy for interior requests.
