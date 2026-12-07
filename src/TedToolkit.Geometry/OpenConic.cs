namespace TedToolkit.Geometry;

internal static class OpenConic
{
    internal static void ValidatePositive(double value, string name)
    {
        if (!(value > 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name, "The length must be positive and finite.");
    }

    internal static ParameterInterval ValidateDomain(ParameterInterval domain)
    {
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The interval must have finite, positive width.");
        return domain;
    }

    internal static double ClampParameter(ParameterInterval domain, double parameter)
    {
        if (!(domain.Length > 0))
            throw new InvalidOperationException("The curve has no parameter domain.");
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        return Math.Clamp(parameter, domain.Min, domain.Max);
    }

    internal static Point3d CheckedPoint(Point3d point) => point.IsFinite ? point
        : throw new ArithmeticException("The conic coordinates exceed the finite double-precision range.");

    internal static CurveDerivatives3d CheckedJet(Point3d point, Vector3d first, Vector3d second, Vector3d third)
    {
        if (!first.IsFinite || !second.IsFinite || !third.IsFinite)
            throw new ArithmeticException("The conic derivatives exceed the finite double-precision range.");
        return new(CheckedPoint(point), first, second, third);
    }

    internal static double LocalY(Frame3d frame, Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must have finite coordinates.", nameof(point));
        return point.OffsetFrom(frame.Origin).Dot(frame.YAxis);
    }

    internal static double CheckedCandidate(double parameter) => double.IsFinite(parameter) ? parameter
        : throw new ArithmeticException("The conic parameter exceeds the finite double-precision range.");

    internal static bool ConfirmParameter(Point3d point, Point3d evaluated, double candidate, out double parameter)
    {
        var withinTolerance = point.OffsetFrom(evaluated).Length <= 1e-12 * (1 + evaluated.MaximumMagnitude);
        parameter = withinTolerance ? candidate : 0;
        return withinTolerance;
    }

    internal static BSplineCurve CreateQuadratic(ParameterInterval domain, Point3d start, Point3d middle, Point3d end,
        ReadOnlySpan<double> weights = default)
    {
        var (min, max) = (domain.Min, domain.Max);
        return new(2, [start, CheckedPoint(middle), end], [min, min, min, max, max, max], weights);
    }

    internal static Frame3d ReverseFrame(Frame3d frame)
    {
        if (!Frame3d.TryCreate(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1), out var reversed))
            throw new ArithmeticException("The reversed conic frame is not representable.");
        return reversed;
    }

    internal static Frame3d TransformFrame(Frame3d frame, Frame3d placement, double scale)
    {
        if (scale == 0 || !double.IsFinite(scale))
            throw new ArgumentOutOfRangeException(nameof(scale), "The scale must be finite and nonzero.");
        var origin = CheckedPoint(frame.Origin.OffsetFrom(default).Scale(scale).AsPoint());
        var sign = Math.CopySign(1, scale);
        if (!Frame3d.TryCreate(origin, frame.XAxis.Scale(sign), frame.YAxis.Scale(sign), out var scaled))
            throw new ArithmeticException("The scaled conic frame is not representable.");
        var transformed = scaled.Then(placement);
        CheckedPoint(transformed.Origin);
        return transformed;
    }
}
