# Numerical integration and ODE stepping

| Native operation | Managed API |
| --- | --- |
| `SmIntegrator::IntegrateIt`, `SmODEEval::Evaluate` | `ScalarIntegration.Integrate` and its scalar-to-ODE callback adapter |
| `SmIntegrator::Trapazoid`, `QRomberg`, `QSimpsons` | `TrapezoidalRefinement.Refine`, `ScalarIntegration.IntegrateRomberg`, `IntegrateSimpson` |
| `SmIntegrator::PolynomialInterpolation` | `PolynomialInterpolation.TryEvaluate` |
| `SmODEIntegrator::RungeKuttaAdvance` | `OdeIntegrator.AdvanceRungeKutta4` |
| `SmODEIntegrator::RungeKuttaCashKarpAdvance`, `RungeKutta5thOrderStep` | `OdeIntegrator.AdvanceCashKarp`, `StepCashKarp` |
| `SmODEIntegrator::RungeKuttaODEIntegrate` | `OdeIntegrator.IntegrateFromZero` |
| `SmODEIntegrator::ModifiedMidpointStep`, `PolynomialExtrapolation`, `BulirschStoerStep` | `OdeIntegrator.AdvanceModifiedMidpoint`, `PolynomialExtrapolator.TryAppend`, `BulirschStoerStepper.Step` |

## Integration and error scaling

In v1.0.2, `IntegrateIt` always uses adaptive Cash–Karp. The original enum
is ignored. The managed scalar entry point uses that path, with a first step
of one tenth of the signed interval width and a minimum of one hundred
millionth of the width. It returns zero for widths below the native absolute
tolerance. The ODE driver can also short-circuit when the endpoints coincide
within the native scaled tolerance or when the supplied initial step is
within scaled tolerance of `1e-12`. The explicit Romberg and Simpson entry
points expose the other compiled routines in the source.

The active native interval driver starts every state component at zero. An
optional per-component scale acts as a lower bound on the computed scale.
The driver computes scales before clipping an overshooting step. It reports
accepted steps at their original sizes and accepted steps after retrials
separately. A no-op preserves the destination and yields zero managed step
counts. A failed solve preserves the interval destination. An evaluator may
reject a sample, and a thrown evaluator exception propagates.

The low-level Cash–Karp step supplies the embedded fifth-minus-fourth order
error and uses the native floor for error scales with small magnitude. The
managed step leaves the supplied scale unchanged. C# allocates the required
fixed-step workspace on direct calls.

## Refinement and extrapolation

Composite trapezoidal refinement reuses earlier estimates. Romberg
extrapolates the four latest estimates to zero squared spacing. It can
subdivide an interval at the sixth refinement. Simpson uses consecutive
trapezoidal estimates and the native 20-refinement limit.

Neville interpolation takes zero-based spans and selects the closest real
sample as the initial estimate. The native routine accepts one-based arrays
and reads the unused parameter at index zero when seeding the nearest-sample
search. The probe sets that slot to the first real sample for direct
interpolation. C# safely uses the documented capacity of 1000 samples and
returns the last additive correction, with zero correction for a single
sample.

Polynomial extrapolation takes successive vectors at distinct abscissas and
returns the estimate at zero and the last correction. The Bulirsch–Stoer
stepper supplies the squared modified-midpoint spacings. It keeps the
selected order for calls that continue from the preceding endpoint with
the recommended next step and the same tolerance. The managed stepper uses
a fixed component count and preserves the incoming state on a failed
step. The native routine can write partial extrapolations into that state
before reporting failure. Managed status values distinguish nonfinite
evaluation, invalid accuracy, step resolution, and the step limit.

The pinned native test harnesses have no standalone test entry for these
routines. The migration adds zero TUnit cases. The managed probe compares 347
values in 73 groups. Results and corrections use `1e-12 + 1e-11 *
abs(expected)`. Statuses, completed step counts, and evaluator call counts are
compared exactly. It also checks closed-form scalar integrals, a coupled ODE
with forward and reverse domains, and analytic polynomial interpolation and
extrapolation.
