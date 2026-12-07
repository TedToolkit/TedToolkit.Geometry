# Local C¹ cubic interpolation

`BSplineCurve.TryInterpolateCubicC1` constructs a clamped polynomial cubic
on [0, 1] from at least three ordered points. The local Akima estimate uses
four neighboring chords. Open ends extrapolate the missing chords. When
the endpoints are less than `1e-7` model units apart, the estimate wraps the
chords and retains the supplied endpoint positions.

The construction normalizes each tangent, solves a quadratic for the handle
length on each segment, and uses cumulative segment lengths to place the
knots. Distinct samples that bound positive-length spans contribute two
controls each. Interior sample parameters have double knots, where position
and first derivative agree from both sides.
