# pseudoboxes

| Native geometry operation | Managed API |
| --- | --- |
| Default, copy, basis-and-interval, and `SmExtent3d` constructors or assignment | `Empty`, value assignment, `TryCreate`, constructor from `Bounds3d` |
| `Init`, `InitBasis`, `SetBasis` overloads, `GetBasis` | `Clear`, `WithWorldBasis`, `TryWithBasis`, `TryWithBasisVector`, `Basis`, `GetBasis` |
| `SetIntervals`, `SetInterval`, `GetIntervals`, `GetInterval`, `SetUnbounded` | `WithIntervals`, `WithInterval`, `Intervals`, `GetInterval`, `WithUnboundedIntervals` |
| `SetMinMax` and individual minimum and maximum setters | `TryWithBounds`, `TryWithFirstMinimum`, `TryWithFirstMaximum` |
| `AddPoint3d`, `ExpandAbsolute`, `ExpandSweep`, `Union` | `Include`, `Expand`, `ExpandSweep`, `TryUnion` |
| `Evaluate`, `EvaluateAbsolute`, `Invert`, `InvertAbsolute`, `ConvertAbsoluteToNormal` | `Evaluate`, `EvaluateAbsolute`, `TryInvert`, `TryInvertAbsolute`, `TryNormalizeCoordinates` |
| `GetIntervalSizes`, `GetMaxDimension`, `GetXYArea`, `GetVolume` | `Size`, `MaximumLength`, `BaseArea`, `SignedVolume` |
| `GetCorners`, `CalcCorners`, `GetEdges`, `GetPlanes`, `CalcPlanes` | `GetCorners`, `GetEdges`, `GetFacePlanes` |
| `ContainsPoint3d`, `AreDisjoint`, `IsContainedBy`, `ClassifyPoint3d` | `Contains`, `IsDisjointFrom` overloads, `IsContainedBy`, `Classify` |
| `DistanceToPoint`, `DistanceToPlane`, `IntersectLine`, world-axis `GetU/V/WInterval` | `DistanceTo`, `DistanceToPlane`, `TryGetLineCrossings`, `GetWorldAxisLineInterval` |
| `IsPointSized`, `IsLinear`, `IsPlanar` | The same named methods with deviation and geometry outputs |
| `IsInit`, `IsBounded`, `HasNegativeVolume`, `AssertDefined`, `AssertValid`, native equality | `IsInitial`, `IsBounded`, `BoundaryKinds`, `HasNegativeVolume`, `IsDefined`, `IsValid`, `IsApproximatelyEqualTo` |
| `IsAxisAligned`, `AreAligned`, `ApproximateUnbounded` | `TryGetWorldAxisAlignment`, `TryGetBasisAlignment`, `ApproximateUnbounded` overloads |
| `SmExtent3d::Circumscribe` and construction from a pseudobox | `GetAxisAlignedBounds` |
| `ProjectToPlane`, `AreProjectDisjoint` | `TryProjectToPlane`, `IsProjectedDisjointFrom`, and `PlaneProjection3d` factories |

The complete basis setter stores an orthogonality flag. A single raw basis
replacement preserves that flag and stores the supplied vector's magnitude.
`TryWithBounds` applies each valid axis and returns false if any pair is reversed.
The six native single-bound setters all act on the first interval in this
baseline. The managed API exposes their two shared behaviors, while
`WithInterval` replaces a specifically chosen interval.

The separation predicate uses the outward face planes of both operands.
The unsigned plane-distance scan retains the native tolerance and corner order.
Planarity follows the pinned SolidCore `geom/pseudo_box.rs::is_planar` rule.
The normal is the cyclic cross product of the two basis vectors spanning
the face across the last flat interval. This applies to oblique bases as
well as orthogonal bases.
The signed world-axis indices used by `GetAxisAlignedBounds` preserve the
native interval permutation. For a signed alignment of `(-2, 3, 1)`, the returned
XYZ intervals are the negated second, the third, and the first basis intervals.
The remaining cases enclose the corners of a bounded box or return fully
unbounded extents for an oblique unbounded box.

Parallel, perspective, and rotational projections choose their basis using the
respective native direction formulas. The pinned routine projects corner samples
along the supplied direction in all three modes. The rotational path also
tests interior edge parameters from the factored native quadratic. The managed
projection returns false for unusable inputs or a basis that cannot be inverted.
Sampling approximation returns the padded intervals separately so they can be
applied in the caller's chosen basis.

C# supplies ordinary exact equality, lifetime, formatting, and type identity.
Native display-list drawing belongs to the host scope.
