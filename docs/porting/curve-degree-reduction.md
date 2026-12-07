# B-spline curve degree reduction

`BSplineCurve.ReduceDegree(tolerance, asFarAsPossible)` lowers the degree
by one or repeats down to the lowest accepted degree. It returns the
curve and number of degrees removed. A linear input and a rejected first
step return the original curve. Repeated mode also returns the original
curve when the budget is zero. A successful edit retains the original
active domain and clamps its endpoints when needed.

Each step isolates the Bézier spans and inverts degree elevation from
both ends of each span. When the source degree is odd, the central
control is the average of the two recovered controls. The polynomial
and rational cases share the same normalized homogeneous recurrence.
Reassembly removes one copy of each distinct source knot and preserves
the two sides of full-multiplicity breaks. A candidate with a nonpositive
rational weight is rejected.

For acceptance, the candidate is elevated back to the source degree and
compared over the source knot spans. Bézier hull bounds certify the
model-space position difference over each entire span at corresponding
parameters. A repeat uses the original curve for every bound. The pinned
C++ implementation instead accumulates estimated errors from individual
spans and degree steps. Its rational error check also scales the budget
in homogeneous coordinates and limits some reconstructed join weights.
