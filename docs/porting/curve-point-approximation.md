# Ordered point approximation

`BSplineCurve.TryApproximatePoints` constructs a clamped polynomial B-spline
from points in traversal order, on the parameter interval [0, 1]. Open fits
interpolate both endpoint positions. Closed fits wrap at the first point
and append that point to the data if the last point is different.

| Fit | Endpoint and seam behavior |
| --- | --- |
| Open without a tolerance | Chord-length least squares at the native control count. Optional directions are scaled by the total length of the sample chain. |
| Closed without a tolerance | Local least squares near the seam estimates shared derivatives through degree minus one. A supplied end vector, or a start vector when the end vector is absent, specifies the shared first derivative. |
| Open with a tolerance | Optional endpoint vectors specify exact first derivatives. The fit starts from degree-two interpolation, removes knots within sampled error, and refits as it increases the degree. |
| Closed with a tolerance | A fit through the rotated point set estimates a shared first derivative. The fitted curve uses that derivative at both ends. |

The tolerance paths use per-sample removal bounds from the affected B-spline
basis functions. When increasing degree, they keep the interior knots and
solve for new controls before updating the point parameters. A candidate
must satisfy the requested point distances, apart from rounding, to be
returned. The bounded path starts at degree two. The unbounded path also
supports degree one.
