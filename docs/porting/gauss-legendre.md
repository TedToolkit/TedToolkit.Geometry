# Gauss–Legendre quadrature

| Native contract | Managed API |
| --- | --- |
| `SM_gauss_pt`, `SM_gauss_wt`, `N_gauss_pt`, `N_gauss_wt` | `GaussLegendreRule.GetNodes(pointCount)` returns ordered, read-only location-weight pairs |
| `SM_LinearGaussPtCount`, `N_LinearGaussPtCount` | `GetPointCount(polynomialDegree)` |
| `SM_LinearNtgrlDegree` | `GetPolynomialDegree(pointCount)` |
| `SM_GPT_SCALE`, `SM_GPT_OFFSET`, `SM_SCALE_GPT_LOC` and NLib counterparts | `GaussLegendreNode.MapTo(start, end)` applies the affine change of variables to the location and weight |

Orders run from 1 to 40. Degree conversion accepts 0 through 79 and throws for
inputs outside the table. Degree 0 follows the native conversion formula and
uses the one-node rule. The native zero-order table entry is a sentinel.
`MapTo` preserves the interval direction. A reversed interval has negative
weights and a zero-width interval has zero weights. The same samples can be
combined across axes for rectangular parameter domains.

Searches of both pinned native test harnesses found no standalone Gauss table
test. This slice adds zero TUnit cases. The C# probe compares the canonical
doubles exactly and mapped values within `1e-15 * max(1, abs(expected))`. It
also integrates each monomial through the rule's degree of exactness and
compares against the analytic moment on [−1, 1] at absolute tolerance `1e-14`.
