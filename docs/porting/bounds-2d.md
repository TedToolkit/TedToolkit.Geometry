# two-dimensional bounds

| Native geometry operation | Managed API |
| --- | --- |
| Default, point, two-point, coordinate and two-interval constructors, `Init`, `Set` | `Empty`, constructors, and C# value assignment |
| Constructor from `SmExtent3d` | `Bounds3d.XY` |
| `SetMinMax`, `SetUInterval`, `SetVInterval`, single-edge setters | `TryWithBounds`, `WithU`, `WithV`, `TryWithUMinimum`, `TryWithUMaximum`, `TryWithVMinimum`, `TryWithVMaximum` |
| `AddPoint2d`, `SetUnbounded`, `Transpose`, `ExpandAbsolute`, `ExpandRelative`, `Scale` | `Include`, `Unbounded`, `Transpose`, `Expand` overloads, `ExpandRelative`, `Scale` |
| Corner and individual-coordinate getters, `GetUInterval`, `GetVInterval` | `Min`, `Midpoint`, `Max`, `U`, `V` |
| `GetSize`, `XLength`, `YLength`, `GetMinLength`, `GetMaxLength`, `GetMaxDimension` | `Size`, `Width`, `Height`, `MinimumLength`, `MaximumLength`, `MaximumMagnitude` |
| `Union`, `Intersect`, `AreDisjoint`, `IsContainedBy`, distance operations | `Union`, `TryIntersect`, `IsDisjointFrom`, `IsContainedBy`, `MinimumDistanceTo`, `MaximumDistanceTo`, squared variants, `MaximumBoundaryDistanceTo` |
| `AreEqual`, native equality, `IsDegenerate`, `IsPoint`, `IsLine`, `HasNegativeArea`, `IsInit` | `HasSameBounds`, `IsApproximatelyEqualTo`, `IsDegenerate`, `IsPoint`, `IsLine`, `HasNegativeArea`, `IsInitial` |
| `IsBounded`, `AnyBounds`, `AssertValid`, `AssertDefined` | `IsBounded`, `HasBounds`, `BoundaryKinds`, `IsValid`, `IsDefined` |
| `ContainsPoint2d`, `ContainsPoint2dRelative`, `ClassifyPoint2d`, `ClassifyPointDir2d` | `Contains` overloads, `ContainsRelative`, `Classify`, `ClassifyDirection` |
| `IsTouchingOnePointAt2DCorner`, `IsPoint2dOnBoundary`, `GetPoint2dBoundaries`, `GetInsideSectorAtPoint2d` | `TouchesAtCorner`, `IsOnBoundary`, `TryGetBoundaryInwardVector`, `GetBoundaryEdges`, `GetInteriorSectorDegrees` |
| `ContainsPeriodicPoint2d`, `AreDisjointPeriodic`, `IntersectPeriodic` | `ContainsPeriodic`, `IsDisjointPeriodicFrom`, `IntersectPeriodic` |
| `Evaluate`, `EvaluateU`, `EvaluateV`, `Inversion`, `ClampPoint2d`, `GetULeftEval`, `GetVLeftEval` | `Evaluate`, `EvaluateU`, `EvaluateV`, `TryInvert`, `Clamp`, `IsOnUMinimumSide`, `IsOnVMinimumSide` |
| `ClipLine2d`, `IntersectWithInfiniteLine`, `Point2dMapToDomain`, `ApproximateUnbounded` | `ClipLine`, `TryIntersectLine`, `TryMapTo`, `ApproximateUnbounded` overloads |

The two-point constructor orders each axis. The scalar and interval constructors
preserve the encoded endpoint order, as do signed scaling and expansion. This
allows `HasNegativeArea` to report a reversed axis. The `U` and `V` getters
order the endpoints when exposing individual intervals, matching the native getters.
The port retains the native empty and unbounded encodings. Ordinary C# equality
compares the stored value. The native tolerant comparison has a named method.

Boundary predicates classify the supporting lines and can report an edge for a
point outside the rectangle. `ClassifyDirection` follows the pinned routine,
which derives its angle from the point coordinates and ignores the direction
argument. `GetInteriorSectorDegrees` returns an empty interval for an interior
point. Both details are included in the native comparisons. An infinite line
intersection uses the exact edge coordinate and applies tolerance to the
other coordinate when accepting each crossing. Degenerate axes can invert to
one, and the near-parallel clip path keeps the native `1e20` failure encoding.

The port uses C# value assignment, formatting, and type identity in place of
native copy, diagnostic logging, and RTTI machinery. Drawing through native
display lists belongs to the host scope. [`Bounds3d`](bounds-3d.md) supplies the
encoded corners and XY projection needed here, including the Z = 0 result of
unbounded approximation.
