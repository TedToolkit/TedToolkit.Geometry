# one-dimensional parameter interval

| Native geometry operation | Managed API |
| --- | --- |
| Empty, point and two-bound constructors, `Init`, and `IsInit` | Default value, `Empty`, the point and two-bound constructors, and `IsInitial` |
| `AddValue`, `SetMinMax`, `SetMin`, `SetMax` | `Include`, `TryWithBounds`, `TryWithMinimum`, `TryWithMaximum` |
| `SetUnbounded`, `IsBounded`, `AnyBounds` | `Unbounded`, `BoundaryKind`, `IsBounded`, `HasBounds` |
| `GetMin`, `GetMax`, `GetMid`, `GetLength`, `GetMaxDimension` | `Min`, `Max`, `Midpoint`, `Length`, `MaximumMagnitude` |
| `ExpandAbsolute`, `ExpandRelative`, `Scale`, `Negate`, `Translate` | `Expand`, `ExpandRelative`, `Scale`, `Negate`, `Translate` |
| `ClampValue`, `SnapValue`, `OnlySnapValue` | `Clamp`, `ClampAndSnap`, `Snap` |
| `Evaluate`, `Inversion`, `GetTLeftEval` | `Evaluate`, `TryInvert`, `IsOnMinimumSide` |
| `Union`, `Intersect`, `MaximumDistance`, `MinimumDistance`, `DistanceFrom` | `Union`, `TryIntersect`, `MaximumDistanceTo`, `MinimumDistanceTo`, `DistanceTo` |
| `AreDisjoint`, `AreOverlapping`, both `AreEqual` forms, `operator==` | `IsDisjointFrom`, `Overlaps`, `HasSameBounds` overloads, `IsApproximatelyEqualTo` |
| `IsContainedBy`, `ContainsValue`, `ContainsValueRelative`, `IsValueOnBoundary`, `ClassifyPoint` | `IsContainedBy`, `Contains`, `ContainsRelative`, `TryGetOtherBoundary`, `Classify` |
| `IsDegenerate`, `HasNegativeLength`, `ApproximateUnbounded` | `IsDegenerate`, `HasNegativeLength`, and both sampling result forms of `ApproximateUnbounded` |
| `PeriodicWrap`, `ClampPeriodicValue`, `IntersectPeriodic`, `IsClosed` | `Wrap`, `ClampPeriodic`, `TryIntersectPeriodic`, `IsClosed` |
| `AreDisjointPeriodic`, `ContainsPeriodicValue`, `IsValueOnPeriodicBoundary` | `IsDisjointPeriodicFrom`, `ContainsPeriodic`, `IsOnPeriodicBoundary` |

The value preserves SMLib's initial and unbounded endpoint encodings. The native
scale-sensitive comparison has an explicit method so ordinary C# equality keeps
value semantics. Failed bound replacement retains the previous value. A successful
inverse of a contained point on a zero-length interval yields NaN, as in the native
implementation. Period reduction uses a remainder while preserving the native
choice of seam endpoint for integer periods. This changes floating-point rounding
relative to repeated subtraction for some large period counts.

Native copy, assignment and destruction correspond to C# value lifetime. Bounds
and initialization are represented directly in the type. `Dump`, native type tags,
and the assert-reporting transport are implementation or diagnostic utilities.
