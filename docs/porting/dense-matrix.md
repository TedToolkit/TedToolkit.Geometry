# dense matrix

| Native numerical operation | Managed API |
| --- | --- |
| Dimension, copy, and three-row constructors, `SetSize`, assignment | Constructors, `Clone`, `FromRows`, `Resize`, `CopyFrom` |
| Row and flat element access and updates | Row-column and flat indexers, `GetRowSpan`, `CopyTo` |
| `GetMaxDimension`, `GetMaxDiagonalDimension`, `IsSymmetric`, `IsEqual` | `GetMaximumMagnitude`, `GetMaximumDiagonalMagnitude`, `IsSymmetric`, `IsApproximatelyEqualTo` |
| `Clear`, `MakeIdentity`, `SwapRows`, `Transpose` | `Clear`, `TrySetIdentity`, `TrySwapRows`, `Transpose` |
| `Add`, `Subtract`, `Multiply`, `MultiplyBy`, `MultiplyVector` | `Add`, `Subtract`, `Multiply` overloads, `Scale` |
| `LUDecompose`, `SolveWithLUMatrix`, `SolveLinearSystem`, `Invert` | `FactorLu`, `LuFactorization.Solve`, `DenseMatrix.Solve`, `TryInvert` |
| `Rank`, `MakeRowEchelon`, `SolveZeroLinearSystem` | `GetRank`, `ToRowEchelon`, `TrySolveHomogeneous` |
| `Compute3x3Determinant`, `Compute3x3EigenValues`, `Compute3x3EigenVectors`, `EigenSystemJacobiSolver` | `TryGetDeterminant3x3`, `TryGetEigenvalues3x3`, `TryGetEigenvectors3x3`, `TryGetSymmetricEigensystem` |
| `SVDecompose`, `SolveWithSVDMatrices` | `TryFactorSvd`, `SingularValueDecomposition.TrySolve` |

Matrix arithmetic returns newly allocated results, except for the explicit
mutators. Matrix-vector multiplication sizes its result by the row count.
The diagonal magnitude reads the available diagonal for rectangular input.
Formatting, lifetime, and memory accounting use the managed runtime.

## Linear solves and eigensystems

[`LuFactorization`](../../src/TedToolkit.Geometry/LuFactorization.cs)
reproduces scaled row pivoting and stores the sequential swap indices and
packed coefficients. A row whose maximum absolute coefficient is below
`1e-12` is singular at factorization. A smaller-than-tolerance pivot becomes
`+1e-12` or `-1e-12` according to its original sign test, including a negative
replacement for zero. The returned `RegularizedPivot` status accompanies
usable factors and the one-shot solve's candidate solution. Inversion requires
an unregularized factorization. The native compatibility limit for LU is order
1000. The same factors serve repeated right-hand sides and allow overlapping
right-hand-side and solution spans.

Row-echelon reduction uses the first eligible pivot in each active column
and preserves the prefix columns of each already reduced submatrix. The
homogeneous solver retains the native principal-minor procedure and its
candidate acceptance rules. An isolated one-by-one zero-matrix probe in the
Windows reference wheel exited with `0xC00000FD`. The managed base case directly
returns `[1]`.

The special 3×3 eigenvalue method evaluates the characteristic polynomial
through [the cubic solver](polynomial-roots.md) and sorts the real solutions.
The Jacobi method accepts nonempty symmetric matrices, preserves the managed
source matrix, and returns ascending eigenvalues with matching eigenvector
columns. It retains the native rotation count and sweep limit. The 3×3
eigenvector adapter returns false for invalid input or failed convergence.

## Singular value decomposition

[`SingularValueDecomposition`](../../src/TedToolkit.Geometry/SingularValueDecomposition.cs)
uses Householder bidiagonal reduction and implicit QR diagonalization. An `m × n`
input requires `m ≥ n > 0`. The snapshot holds `U` of size `m × n`, the `n`
nonnegative singular values, and `V` of size `n × n`, in the native iteration order.
The managed code returns false when the QR steps reach their limit without
convergence or the factors contain nonfinite entries. In the pinned source,
the nonconvergence error check is inside a loop that exits before reaching it.

The solver takes `m` right-hand-side entries and writes `n` solution entries.
The native ABI requires an `m`-entry destination and writes its first `n` entries.
With truncation enabled, the largest singular value must be at least `tolerance`.
Values strictly below `largest * m * tolerance` are omitted along with exact
zeros. The default tolerance is `6e-8`. C# applies truncation for the current
solve and preserves the factor snapshot. Each vector getter returns a copy.
