# three-dimensional bounds

| Native geometry operation | Managed API |
| --- | --- |
| Default, point, two-point, scalar and copy constructors, `Init` | `Empty`, constructors, and C# value assignment |
| `AddPoint3d`, `SetMinMax`, `SetUnbounded` | `Include`, `TryWithBounds`, `Unbounded` |
| Axis interval and single-side setters | `WithX`, `WithY`, `WithZ`, `TryWithMinimum`, `TryWithMaximum` |
| `ExpandAbsolute`, `ExpandRelative`, `Scale` | `Expand`, `ExpandRelative`, `Scale` |
| Corner, midpoint, indexed coordinate, and interval getters | `Min`, `Midpoint`, `Max`, `GetAxis`, `X`, `Y`, `Z` |
| `GetUVDomain`, `GetVWDomain`, `GetUWDomain` | `XY`, `YZ`, `XZ` |
| `GetSize`, `XLength`, `YLength`, `ZLength`, `GetMaxLength`, `GetMaxDimension` | `Size`, `MaximumLength`, `MaximumMagnitude` |
| `GetCorners`, `GetEdges`, `GetPlanes` | `GetCorners`, `GetEdges`, `GetFacePlanes` |
| `Union`, `Intersect`, `AreDisjoint`, `IsContainedBy` | `Union`, `TryIntersect`, `IsDisjointFrom`, `IsContainedBy` |
| Distances between extents and `DistanceToPlane` | `MinimumDistanceTo`, `MaximumDistanceTo`, squared variants, `SignedDistanceToPlane` |
| `SubdivideLargestDirection`, `ComputeSphereBound`, `ComputeConeBoundTo` | `SubdivideLongestAxis`, `GetBoundingSphere`, `TryGetBoundingConeTo` |
| `ContainsPoint3d`, `ContainsLineSeg3d`, `ContainsPoint3dRelative` | `Contains`, `ContainsEitherEndpoint`, `ContainsRelative` |
| `ClassifyPoint3d`, `IsPoint3dOnBoundary` | `Classify`, `IsOnBoundary`, `TryGetBoundaryInwardVector` |
| `IntersectsLine3d`, `IntersectLine` | `IntersectsLine`, `TryGetLineCrossings` |
| `Evaluate`, `Invert`, `ClampPoint3d`, `SnapPoint3dToBoundary` | `Evaluate`, `TryInvert`, `Clamp`, `SnapToBoundary` |
| Native equality, `IsPointSized`, `HasNegativeVolume`, `IsPositiveVolume`, `IsPositiveArea`, `IsInit` | `IsApproximatelyEqualTo`, `IsPointSized`, `HasNegativeVolume`, `HasPositiveVolume`, `HasPositiveXYArea`, `IsInitial` |
| `IsBounded`, `AnyBounds`, `AssertValid`, `AssertDefined`, `ApproximateUnbounded` | `IsBounded`, `HasBounds`, `BoundaryKinds`, `IsValid`, `IsDefined`, `ApproximateUnbounded` overloads |
| Constructor from `SmPseudoBox`, `Circumscribe` | [`PseudoBox3d.GetAxisAlignedBounds`](pseudobox-3d.md) |

The scalar constructor and signed scaling preserve endpoint order, while the
two-point constructor orders the two coordinates of each axis. The axis
properties give ordered intervals and `GetAxis` exposes the raw pair. Exact
C# equality operates on the stored value. The native scale-dependent comparison
has a named method.

`ContainsEitherEndpoint` reflects the upstream segment predicate, which uses
either endpoint's membership. The infinite-line predicate also accepts
point-sized directions by testing the origin. The crossing query reports invalid
input separately from a valid line with no crossings and retains the native
unbounded parameter encoding. A zero-length axis can make an inverse component
NaN or infinite, following the original division and range checks. When both
faces on an axis qualify, snapping chooses the maximum face and the inward
vector chooses the minimum face.

The managed intersection yields `Empty` on disjoint inputs, corresponding to
the native call with a freshly initialized output. The managed sampling box
uses the same finite-window and padding rules as native extents. Diagnostic
formatting, value lifetime, and type identity are supplied by C#. Native
display-list drawing belongs to the host scope.
