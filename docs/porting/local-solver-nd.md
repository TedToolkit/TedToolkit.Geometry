# Multidimensional local solving

| Native operation | Managed API |
| --- | --- |
| `SmExtentNd` construction, indexing, and `ClampVector` | Immutable `ParameterDomain`, dimension and indexed intervals, `Clamp` with optional boundary counters |
| `SmEvalNFunctionsObject::Evaluate`, `HasIntervals`, `SetIntervals`, `IsConverged` | `LocalSystemFunction` receives the optional domain and reports acceptance or secondary accuracy via `LocalSystemEvaluation` |
| `SmEvalNFunctionsObject::ComputeJacobian` | `NumericalJacobian.TryCompute` |
| `SmLocalSolveNd::SolveIt`, step cutting, iteration and boundary setters | `LocalSolverNd.Solve` and immutable `LocalSystemOptions` |
| `GetTerminationReason`, `m_lCurrentIteration`, `GetFoundAccuracy` | `LocalSystemResult` reports outcome, iteration position, residual, and boundary counts |

The native `SmLocalSolveNd::ComputeJacobian` declaration has no separate
compiled implementation in the pinned source. The managed Jacobian entry
uses the implemented callback helper. The active native solver leaves
`m_dFoundAccuracy` at its default. The managed residual is calculated
from the selected evaluation.

## Newton steps and parameter bounds

The solver applies the supplied initial guess before constraining trial
steps. Acceptance can come directly from the evaluator or from the
sum of absolute equation values. The optional secondary quality check
applies to the initial residual test. Each Newton iteration solves
`J Δ = −F` with the [pivoted dense LU](dense-matrix.md). A regularized
pivot can supply a usable step. Singular systems can still return a
candidate that satisfies the requested acceptable accuracy.

Ordinary bounded axes are clamped. Periodic axes wrap independently and
leave the boundary counters unchanged. Coordinates with an unbounded
endpoint pass through. A change of at most `1e-12` is applied without
counting a hit. `ParameterDomain` copies input coordinates to the
destination before mapping them, including when the spans overlap.

After a significant clamp, the solver may also try a step scaled along
its original direction. It selects the successful candidate with the
lower residual and preserves that candidate's Jacobian and evaluator
acceptance flag. The pinned C++ path can retain the other candidate's
Jacobian or convergence flag. Failed samples are excluded from selection
in C#. A failed initial evaluation returns `EvaluationFailed` and an
unavailable residual. A failed later trial retains the best evaluated
vector when the best residual is below the native `1e20` sentinel.
The native failure probes include spurious accepted guesses on these paths.

The optional line search reduces a nonimproving step in factors of ten
and can retry the opposite direction. The solver retains the best
observed residual across iterations. The total-hit policy counts a
coordinate only when the raw step exceeds one thousandth of its interval
width. The all-coordinate policy uses the native scan order and exits on
the third recorded all-coordinate hit. The ignore policy still applies
clamping and periodic wrapping.

## Finite-difference Jacobian

The helper perturbs one parameter at a time in both directions by
`1e-6 * (1 + abs(x))`. Optional intervals clamp the individual stencil
coordinates to their stored endpoints, which can produce a one-sided
difference. Both samples request equation values without a Jacobian.
A spacing below `1e-12` fails. Rows represent equations and columns
represent parameters. Managed differentiation updates the destination
only after all columns succeed and works from a copy of the parameters.
The native source can leave a failed perturbation in the input array.

## SolidCore comparison

[Multivariate solver tests](../../tests/TedToolkit.Geometry.Tests/MultivariateSolverParityTests.cs)
replay the fixed revision's Newton and finite-difference regressions from
`geom/local_solve_nd.rs`. A saved best point is evaluated once more before
its residual can certify a solution. A declined evaluation returns that
point with `EvaluationFailed` and an unavailable residual.
