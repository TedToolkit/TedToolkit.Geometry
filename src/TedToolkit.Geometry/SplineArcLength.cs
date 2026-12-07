namespace TedToolkit.Geometry;

internal static partial class SplineArcLength
{
    internal static double Measure(ReadOnlySpan<double> knots, int degree, ParameterInterval? interval,
        double relativeTolerance, Func<double, double, double, double> measureSpan)
    {
        ValidateRelativeTolerance(relativeTolerance);
        return MeasureSpans(knots, degree, interval, relativeTolerance, measureSpan, absolute: false);
    }

    internal static double MeasureAbsolute(ReadOnlySpan<double> knots, int degree, ParameterInterval interval,
        double absoluteTolerance, Func<double, double, double, double> measureSpan) =>
        MeasureSpans(knots, degree, interval, absoluteTolerance, measureSpan, absolute: true);

    private static double MeasureSpans(ReadOnlySpan<double> knots, int degree, ParameterInterval? interval,
        double tolerance, Func<double, double, double, double> measureSpan, bool absolute)
    {
        var domainStart = knots[degree];
        var domainEnd = knots[^(degree + 1)];
        var start = interval?.Min ?? domainStart;
        var end = interval?.Max ?? domainEnd;
        if (!(domainStart <= start && start <= end && end <= domainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));

        var length = new CompensatedSum();
        var span = SplineBasis.FindSpan(knots, degree, start);
        if (absolute && start < end)
        {
            var spanCount = 0;
            for (var index = span; knots[index] < end; index++)
                if (knots[index] < knots[index + 1])
                    spanCount++;
            tolerance /= spanCount;
        }
        while (start < end)
        {
            var next = Math.Min(end, knots[++span]);
            if (next > start)
                length.Add(measureSpan(start, next, tolerance));
            start = next;
        }
        if (!double.IsFinite(length.Value))
            throw new ArithmeticException("The arc length exceeds the finite double-precision range.");
        return length.Value;
    }

    internal static void ValidateRelativeTolerance(double relativeTolerance)
    {
        if (!(relativeTolerance > 0 && relativeTolerance <= 1))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));
    }

    // SmCurve::ApproximateLength(interval, 10) visits eleven parameter sites.
    internal static double EstimateSpanChordLength(double start, double end, Func<double, SplineKnotSide, Point3d> evaluate) =>
        CurveLength.MeasureChords(new(start, end), 10, evaluate, SplineKnotSide.Left);

    internal static double IntegrateSpan(double start, double end, double relativeTolerance,
        Func<double, SplineKnotSide, double, double> scaledSpeed) =>
        IntegrateSpan(start, end, relativeTolerance, scaledSpeed, absolute: false);

    internal static double IntegrateSpanAbsolute(double start, double end, double absoluteTolerance,
        Func<double, SplineKnotSide, double, double> scaledSpeed) =>
        IntegrateSpan(start, end, absoluteTolerance, scaledSpeed, absolute: true);

    private static double IntegrateSpan(double start, double end, double tolerance,
        Func<double, SplineKnotSide, double, double> scaledSpeed, bool absolute)
    {
        var estimate = Quadrature(start, end, 16);
        var remainingSubdivisions = 4096;
        return Refine(start, end, estimate, absolute ? tolerance : estimate * tolerance, 0);

        double Refine(double lower, double upper, double fine, double errorBudget, int depth)
        {
            var coarse = Quadrature(lower, upper, 8);
            if (Math.Abs(fine - coarse) <= errorBudget)
                return fine;

            var middle = lower + (upper - lower) / 2;
            if (depth == 32 || remainingSubdivisions-- == 0 || !(lower < middle && middle < upper))
                throw new ArithmeticException("Arc-length quadrature did not converge.");

            var halfBudget = errorBudget / 2;
            return Refine(lower, middle, Quadrature(lower, middle, 16), halfBudget, depth + 1) +
                Refine(middle, upper, Quadrature(middle, upper, 16), halfBudget, depth + 1);
        }

        double Quadrature(double lower, double upper, int nodeCount)
        {
            var width = upper - lower;
            var length = 0d;
            foreach (var node in GaussLegendreRule.GetNodes(nodeCount))
            {
                var parameter = Math.FusedMultiplyAdd(width, (1 + node.Location) / 2, lower);
                // A mapped interior node can round to a span boundary.
                var side = parameter == upper ? SplineKnotSide.Left : SplineKnotSide.Right;
                length += (node.Weight / 2) * scaledSpeed(parameter, side, width);
            }
            if (!double.IsFinite(length))
                throw new ArithmeticException("The arc-length integrand exceeded the finite double-precision range.");
            return length;
        }
    }
}
