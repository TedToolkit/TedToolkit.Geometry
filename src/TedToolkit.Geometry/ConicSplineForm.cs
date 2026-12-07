// Adapts the analytic curve forms in SolidCore's eval/form.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Builds exact rational conic forms on a common parameterization of quarter arcs.</summary>
/// <remarks>Every form with the same angular frame uses the same parameter at a given angle. One turn adds four to the parameter.</remarks>
public static class ConicSplineForm
{
    internal const double QuarterTurn = Math.PI / 2;
    private const double EighthTurn = Math.PI / 8;
    internal const double QuarterSlack = 1e-12;
    internal const double TurnSlack = 1e-9;
    private static readonly double HalfAngleTangent = Math.Tan(EighthTurn);

    /// <summary>Maps an unwrapped angle in radians to its rational quarter-arc parameter.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite.</exception>
    public static double ParameterAtAngle(double angleRadians)
    {
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        var quarter = QuarterAtAngle(angleRadians);
        var angleInQuarter = Math.Clamp(angleRadians - quarter * QuarterTurn, 0, QuarterTurn);
        var fraction = .5 * (1 + Math.Tan(.5 * angleInQuarter - EighthTurn) / HalfAngleTangent);
        return quarter + fraction;
    }

    /// <summary>Maps a rational quarter-arc parameter to its unwrapped angle in radians.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting angle exceeds the finite range.</exception>
    public static double AngleAtParameter(double parameter)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var quarter = Math.Floor(parameter);
        var angle = quarter * QuarterTurn + 2 * (Math.Atan((2 * (parameter - quarter) - 1) * HalfAngleTangent) + EighthTurn);
        if (!double.IsFinite(angle))
            throw new ArithmeticException("The unwrapped angle exceeds the finite range.");
        return angle;
    }

    /// <summary>Builds a circle's exact form and the corresponding modeled parameter interval.</summary>
    /// <param name="circle">The circle with a positive radius.</param>
    /// <param name="startAngleRadians">The unwrapped start angle in radians.</param>
    /// <param name="endAngleRadians">The unwrapped end angle in radians, up to one turn from the start within rounding.</param>
    /// <returns>The quadratic rational spline and the modeled interval in its parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The angles are nonfinite, unordered, or more than one turn apart within a relative tolerance of 1e-9.</exception>
    /// <exception cref="ArgumentException">The radius is zero.</exception>
    /// <exception cref="ArithmeticException">The curve or its interval exceeds the available precision.</exception>
    public static (HomogeneousBSplineCurve Curve, ParameterInterval Interval) Create(
        Circle3d circle, double startAngleRadians, double endAngleRadians)
    {
        if (!(circle.Radius > 0))
            throw new ArgumentException("The circle must have a positive radius.", nameof(circle));
        return Create(circle.Frame, circle.Radius, circle.Radius, startAngleRadians, endAngleRadians);
    }

    /// <summary>Builds an ellipse's exact form and the corresponding modeled parameter interval.</summary>
    /// <param name="ellipse">The ellipse with two positive semiaxis lengths.</param>
    /// <param name="startAngleRadians">The unwrapped eccentric start angle in radians.</param>
    /// <param name="endAngleRadians">The unwrapped eccentric end angle in radians, up to one turn from the start within rounding.</param>
    /// <returns>The quadratic rational spline and the modeled interval in its parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The angles are nonfinite, unordered, or more than one turn apart within a relative tolerance of 1e-9.</exception>
    /// <exception cref="ArgumentException">Either semiaxis length is zero.</exception>
    /// <exception cref="ArithmeticException">The curve or its interval exceeds the available precision.</exception>
    public static (HomogeneousBSplineCurve Curve, ParameterInterval Interval) Create(
        Ellipse3d ellipse, double startAngleRadians, double endAngleRadians)
    {
        if (!(ellipse.XRadius > 0 && ellipse.YRadius > 0))
            throw new ArgumentException("The ellipse must have positive semiaxis lengths.", nameof(ellipse));
        return Create(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, startAngleRadians, endAngleRadians);
    }

    private static (HomogeneousBSplineCurve Curve, ParameterInterval Interval) Create(
        Frame3d frame, double xRadius, double yRadius, double startAngleRadians, double endAngleRadians)
    {
        if (!double.IsFinite(startAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(startAngleRadians));
        if (!double.IsFinite(endAngleRadians) || endAngleRadians <= startAngleRadians ||
            endAngleRadians - startAngleRadians > Math.Tau * (1 + TurnSlack))
            throw new ArgumentOutOfRangeException(nameof(endAngleRadians), "The angular interval must be increasing and at most one turn.");

        var first = QuarterAtAngle(startAngleRadians);
        var count = Math.Max(1, Math.Ceiling(endAngleRadians / QuarterTurn - QuarterSlack) - first);
        var last = first + count;
        var start = Math.Clamp(ParameterAtAngle(startAngleRadians), first, last);
        var end = Math.Clamp(ParameterAtAngle(endAngleRadians), first, last);
        if (!(end > start && count <= 5 && last - first == count))
            throw new ArithmeticException("The angular bounds cannot be represented on the quarter-arc parameterization.");

        var interval = new ParameterInterval(start, end);
        var unit = CreateUnitQuarterArcs(first, (int)count);
        if (count == 5)
            unit = unit.Extract(interval);
        var placement = new Transform3d(frame.Origin, frame.XAxis.Scale(xRadius), frame.YAxis.Scale(yRadius), frame.ZAxis);
        return (unit.TransformAffine(placement), interval);
    }

    internal static double QuarterAtAngle(double angleRadians) => Math.Floor(angleRadians / QuarterTurn + QuarterSlack);

    internal static HomogeneousBSplineCurve CreateUnitQuarterArcs(double firstQuarter, int count)
    {
        var points = new HomogeneousPoint3d[2 * count + 1];
        var knots = new double[points.Length + 3];
        knots.AsSpan(0, 3).Fill(firstQuarter);
        var previous = firstQuarter;
        var from = AxisAtQuarter(firstQuarter);
        var weight = Math.Sqrt(.5);
        points[0] = new(from, 1);
        for (var index = 0; index < count; index++)
        {
            var quarter = firstQuarter + index + 1.0;
            if (quarter - previous != 1)
                throw new ArithmeticException("Consecutive quarter-arc knots cannot be distinguished.");
            var to = AxisAtQuarter(quarter);
            points[2 * index + 1] = new(from.Add(to).Scale(weight), weight);
            points[2 * index + 2] = new(to, 1);
            knots[2 * index + 3] = knots[2 * index + 4] = quarter;
            previous = quarter;
            from = to;
        }
        knots[^1] = previous;
        return new(2, points, knots);
    }

    private static Vector3d AxisAtQuarter(double quarter) => ((quarter % 4 + 4) % 4) switch
    {
        0 => new(1, 0, 0),
        1 => new(0, 1, 0),
        2 => new(-1, 0, 0),
        _ => new(0, -1, 0),
    };
}
