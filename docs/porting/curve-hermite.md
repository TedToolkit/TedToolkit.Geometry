# Quadratic and cubic Hermite interpolation

`BSplineCurve.InterpolateWithDerivatives` fits a clamped quadratic or
cubic spline to simultaneous position and first-derivative samples.
It uses two controls per sample. The generated parameterizations
are uniform, chord length, and centripetal on `[0, 1]`. The
explicit overload retains the given sample parameters and accepts
a compatible clamped expanded knot vector or generates one.

`BSplineCurve.InterpolateWithTangents` uses the direction of each
input vector. For a nondegenerate sample polygon, the magnitude of
each fitted derivative equals the total length of that polygon.
The direction vectors and spline derivatives follow increasing
parameter. The input sample and vector spans are read-only.

The rational overload accepts `RationalSplineSample` records with
Cartesian position and derivative, weight, and weight derivative.
For sampled position `P` and weight `w`, the two homogeneous
equations use `(w P, w)` and `(w P' + w' P, w')`. One banded
factorization solves all four components. The position controls
are dehomogenized for the ordinary `BSplineCurve` representation.
Input sample weights and solved control weights must be positive.

For a supplied quadratic knot vector with a sample off a knot, the
managed collocation retains all basis coefficients. The pinned NLib
quadratic loop drops the third coefficient, which can miss both the
position and derivative at that sample. The replay demonstrates the
difference while verifying the managed residuals and both endpoints.
The replay also demonstrates the native signed-control case and the
managed rejection under the kernel's positive-control-weight
contract. Signed and zero-weight control representation remains an
item in the porting plan.
