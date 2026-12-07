namespace TedToolkit.Geometry.Sketch;

internal static class SketchCurveMeasurements2d
{
    public const double MinimumLength = 1e-12;

    public static Point2d AtSegmentFraction(Point2d start, Point2d end, double fraction)
    {
        var direction = end.OffsetFrom(start);
        return direction.Length <= MinimumLength ? start : Add(start, direction * fraction);
    }

    public static Point2d AtArcFraction(Point2d center, Point2d start, Point2d end, double fraction)
    {
        var radial = start.OffsetFrom(center);
        var phase = ArcFractionPhase(radial, end.OffsetFrom(center), fraction, out _);
        return Add(center, radial.Rotate(phase));
    }

    public static double ArcFractionPhase(Vector2d start, Vector2d end, double fraction, out double phaseGradientScale)
    {
        var sweep = SketchArc2d.CounterclockwiseSweep(start, end);
        var wrapsAtSeam = sweep <= MinimumLength;
        if (wrapsAtSeam)
            sweep = Math.Tau;

        if (start.Length * sweep <= MinimumLength)
        {
            phaseGradientScale = 0;
            return 0;
        }

        phaseGradientScale = wrapsAtSeam ? 0 : fraction;
        return sweep * fraction;
    }

    public static Vector2d CircleFractionDirection(double radius, double fraction)
    {
        var phase = Math.Abs(radius) * Math.Tau > MinimumLength ? fraction * Math.Tau : 0;
        var (sin, cos) = Math.SinCos(phase);
        return new(cos, sin);
    }

    public static double SignedLineDistance(Vector2d direction, Vector2d offset) =>
        direction.Cross(offset) / Math.Max(direction.Length, MinimumLength);

    public static double RoundGap(double distance, double firstRadius, double secondRadius, RoundGapKind kind) => kind switch
    {
        RoundGapKind.Apart => distance - firstRadius - secondRadius,
        RoundGapKind.Crossing => firstRadius + secondRadius - distance,
        RoundGapKind.Nested => Math.Abs(firstRadius - secondRadius) - distance,
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };

    public static Point2d Add(Point2d point, Vector2d vector) => new(point.X + vector.X, point.Y + vector.Y);
}
