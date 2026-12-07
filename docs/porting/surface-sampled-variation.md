# Sampled spline-surface variation

The chord height of a sampled section is its largest perpendicular distance
to the chord line. If the endpoints are closer than `1e-12` model units,
the last usable interior sample supplies the second endpoint. A fully
collapsed section contributes zero. The U and V heights use the maximum
over their respective sections. The diagonal height uses the larger
diagonal estimate.

Turning sums the angles between successive retained edges. Samples closer
than `1e-12` model units to the last retained sample contribute to chord
height and are skipped for turning. The scan continues through the end of
the section. The result reports the largest accumulated turn along each
axis. The sampled quantities serve as geometric estimates. The
[control-net estimator](surface-control-net-variation.md) also considers
control polygon geometry.

```csharp
SurfaceVariationEstimate variation = surface.EstimateSurfaceVariation(uvBounds);
double diagonalHeight = variation.DiagonalChordHeight;
```

## Verification

The pinned probe runs 28 queries over 12 surfaces and confirms that
`sm_ComputeNetConstants` dispatches to the same evaluated results as
`sm_ComputeSurfConstants`. It records a second call with only chord outputs
and a complete grid replay using the position from native `Evaluate`. Chord
heights compare within `2e-12 * max(1, abs(reference))`. Angles use the same
tolerance against the replay and `1e-7` radians against the original
degree outputs, accounting for roundoff in the arccosine of nearly
parallel directions.

| Cases | Observed behavior |
| --- | --- |
| 25 | Managed and original native output agree. |
| 1 full unclamped surface | Native `EvaluatePoint` applies an endpoint basis shortcut at the active U boundary. C# agrees with the full native evaluator, which preserves the unclamped basis. The shortcut changes the U and diagonal chord heights and the U turn. |
| 1 repeated first sample | The original native scan stops at the first step when turning is requested. C# finds the later chord height and turn. The native chord-only result agrees with the C# height. |
| 1 short middle step | The original native scan misses a later quarter-turn. C# keeps the `π/2` turn, and both routes agree on the chord heights. |
