# Sampled curve length

`CurveLength.ApproximateLength` is an extension on `ICurve3d`.
It sums the distances between consecutive samples at uniformly spaced
parameters. The positive `segmentCount` counts chords and defaults to five.
The sample grid has one more point than chords and includes both interval
endpoints. The interval defaults to the natural domain. An unbounded spatial
curve, such as a line, requires an explicit interval of finite width.

Every sample at an interior joint uses the right-hand position, including
when the requested interval ends exactly at that joint. The natural domain
endpoints use their in-domain limits. A chord can bridge a position break
or pass through a portion of the parameter range where projection is
undefined. A pole at a sampled parameter raises `ArithmeticException`.
A finite point interval has zero length.

```csharp
var line = new Line3d(new Point3d(1, 2, 0), new Vector3d(0, 3, 4));
var length = line.ApproximateLength(segmentCount: 11, interval: new ParameterInterval(-2, 3));
```

## Verification

| Cases with different outcomes | Observed behavior |
| --- | --- |
| Two intervals ending at the unclamped active maximum | Native endpoint evaluation fails and the length routine still returns a number. Managed uses the in-domain endpoint. The full-span length of the affine fixture is `2√5`, compared with the native result `1.8√5`. The first chord, away from the failing end, agrees. |
| Pole on the sample grid | Native returns a nonfinite length. Managed raises `ArithmeticException`. |
| Zero chords | Native returns zero. Managed requires a positive count. |
| Interval beyond the active start | Native clamps the exterior samples. Managed requires an interval within the active domain. |
