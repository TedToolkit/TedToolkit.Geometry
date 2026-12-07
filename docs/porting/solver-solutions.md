# Solver solutions

[`SolverSolution`](../../src/TedToolkit.Geometry/SolverSolution.cs) stores
the solution kind, endpoint values and parameters, ordered geometry object
bindings, and optional subdivision nodes. The solution and its endpoints
are immutable. Each object binding can supply its natural or trim domains,
a point evaluator, and a spatial tolerance. Object identity uses reference
equality. These bindings let the shared result operations work with curves,
surfaces, and topology as those geometry types are ported.

| Native operation | Managed API |
| --- | --- |
| `SmSolutionEnd`, `SmSolution` | `SolutionEndpoint`, `SolverSolution`, and `SolutionObject` |
| `GetIndex`, `GetObjectIndexForParameterIndex`, `GetParameterInterval` | `TryGetObjectIndex`, `TryGetParameterOwner`, and `TryGetParameterInterval` |
| `GetPoint`, `GetObjectTolerance` | `TryEvaluatePoint` by index or identity, and `GetObjectTolerance` |
| `ClassifySolutionEnd` | `ClassifyEnd` for the selected endpoint in the directed parameter space |
| `operator==`, `SmSolution::IsEqual` | `IsApproximatelyEqualTo` for stored data and `IsSameSolution` for insertion |
| `SmSolutionArray` storage and validity | `SolutionList` with .NET capacity, copying, resizing, replacement, insertion, removal, and swap |
| `SmSolutionArray::AddSortedSolution`, `RemoveDuplicateSolutions` | `SolutionList.AddSorted` and `RemoveDuplicateParameters` |
| `SmGlobalSolver::IdenticalSolutions` | Overridable `GlobalSolutionAccumulator.CompareSolutions` with the relationship and preferred result |
| `SmGlobalSolver::AddSortedSolution`, `sm_CombineMinMax` | `GlobalSolutionAccumulator.Add` with ordered insertion, objective filtering, range combination, and optional single-result selection |

## Comparison and accumulation

Storage comparison includes both endpoints and ordered object identities.
Duplicate detection additionally accounts for the domain lengths. Both
insertion APIs use one ten-thousandth of the underlying parameter domain
length as a tolerance floor. In the absence of a domain, the list and global
paths use distinct scaled tolerances of `1e-12` and `1e-10`. Objective values
within `1e-6` can be duplicates. The list retains the smaller absolute start
value. The global accumulator's default preference compares signed start
values, and subclasses can override it for seam or singularity behavior.

The two insertion APIs implement their respective five native sort keys.
The global first-two-parameter key requires both coordinates to compare
higher before inserting ahead of an existing result. The global accumulator
merges overlapping ranges and can also merge touching ranges. For an
intersection, a sufficiently tight point encountered after its enclosing
range can split the range at the point. The same point encountered before
the enclosing range is absorbed. This follows the pinned implementation's
order-dependent behavior. The pairwise merge scan runs below 100 results.

For global optimization, an accepted result can change the objective bound
used for pruning. Pass `BestSquared` back through `GlobalLocalSolveResult`
when using the accumulator from a [global traversal](global-solver.md).
The native signed update stores the squared magnitude when a signed
candidate improves the bound. Ray result trimming includes the sum of the
two geometry tolerances when it exceeds the search tolerance.

## Managed storage and object indexing

Managed endpoints hold only supplied coordinates. Unused coordinates are
treated as zeros in comparisons and sort keys. The list reserves owned
capacity and does not borrow a writable caller array. As with .NET lists,
reduce the entry count before setting a smaller capacity. Display output
and native memory management have no geometry operation to port.

The managed parameter lookup advances using each object's declared domain
count. The pinned C++ lookup reuses the first object's dimension while
advancing. The comparison fixture records that a curve followed by a surface
can return the curve's domain for parameter index two. A managed assertion
checks that index two maps to the surface's V domain and evaluates with
the selected surface parameters.

