# Scalar local solving

| Native operation | Managed API |
| --- | --- |
| `SmEvalFunctionObject::Evaluate` | `LocalFunction1d` with a value, derivative, optional root acceptance, and a quiet initial-probe flag |
| `SmLocalSolve1d::SolveByBisection` | `SolveByBisection` with previously evaluated signed bracket endpoints |
| `SmLocalSolve1d::SolveByBrent` | `SolveByBrent` with a three-parameter bracket and an explicit extremum direction |
| `SmLocalSolve1d::SolveIt` | `Solve` with optional interval, periodic seam, and local search objective |
| `SmIterQueue1d::IsOscillating`, `SmLocalSolve1d::SolveOscillating` | Internal Newton history and recovery within `Solve` |
| `GetFoundAccuracy`, `GetTerminationReason`, boundary hit getters, and `m_lIter` | `LocalSolveResult` carries candidate value, outcome, boundary hits, and iteration position |

## Bracketed searches

The bisection entry point uses a secant fraction limited to [0.15, 0.85].
The endpoint roles follow the signs of function values, so the parameter
order can be reversed for decreasing functions. An exact zero or acceptance
by the evaluator ends the search. The numerical-collapse and depth limits
return a bracket candidate, with the mean of both endpoints for a collapsed
tie. The managed result reports these candidates as approximations unless an
endpoint already has a zero residual. A pair of zero endpoint residuals
selects the first endpoint directly.

Brent uses two derivative-based secant proposals and falls back to half of
the distance to the bracket endpoint selected by the derivative sign. It
requires a strictly interior guess, and the caller supplies the initial
bracket. The function value of a maximum is returned in the evaluator's
sign. SMLib returns its internally negated value on that path.

## Newton and recovery

The initial bounded guess is clamped, then a declined evaluation is retried
one thousandth of the interval width inward from the failed parameter.
Newton substitutes a unit slope when the derivative is within `1e-12` of
zero. With an interval, the step limit is based on eight percent of its
width, and attempts near the iteration limit can resume with a halved step
factor. Nonperiodic bounds track consecutive hits and stop on a third hit
of the same side. Periodic bounds wrap across the seam.

The eight-step history compares the alternating step sums to detect
oscillation. Recovery uses the recorded signed bracket or samples the
interior for a new sign crossing. The bracketed recovery can return a
useful discontinuity candidate with a nonzero residual. The extremum
objectives also enable Brent recovery from Newton samples. The native
`SM_SA_BISECTION` selector follows the same Newton and bracket-recovery
path as `SM_SA_NEWTON`. A direct bracket-only call uses `SolveByBisection`.

The native default constructor leaves its internal step-scaling interval
at the empty sentinel. Its negative length can reverse an unconstrained
Newton step, as the linear probe shows. A managed solve with no supplied
interval takes unrestricted Newton steps. Setting `constrainToInterval`
to false with an explicit interval retains step scaling without clamping.
Managed outcomes carry accepted candidates even when the C++ path leaves
the stored termination reason at `UNABLE_TO_CONVERGE`. For a successful
Brent recovery, the managed candidate value corresponds to the returned
parameter.

The pinned native test harnesses have no standalone scalar local-solver
entry. This slice adds zero TUnit cases. Geometry uses of the solver retain
their upstream regression ownership.
