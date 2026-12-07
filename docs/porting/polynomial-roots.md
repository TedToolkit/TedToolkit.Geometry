# polynomial roots

| Native operation | Managed API and behavior |
| --- | --- |
| `SolveQuadraticEqn` and its `SolveQuadricEqn` alias | Three coefficients. Solves lower-degree cases, identifies repeated roots, and retains the native small-negative-discriminant rule. |
| `SolveCubicEqn` | Four coefficients. Reduces to a quadratic when appropriate and otherwise solves the depressed cubic, retaining native root order. |
| `SolveQuarticEqn` | Five coefficients. Reduces to a cubic when appropriate and otherwise solves the depressed quartic through the resolvent cubic and two quadratics. Duplicate candidates are merged within tolerance. |

With `[2, 3, 1]` as the coefficients, `Solve` writes `-1` followed by `-2`.
The input tolerance is positive and finite and defaults to `1e-12`. It governs
degree reduction and numerical classifications. The quadratic routine also
uses the native fixed cutoff for small negative discriminants. For example,
`x² + 1e-7 = 0` is classified as a repeated-root estimate at zero.
