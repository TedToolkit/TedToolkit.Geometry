// Follows the seam rule in SolidCore's eval/uv.rs.

namespace TedToolkit.Geometry;

internal static class PeriodicParameterMath
{
    // The spatial loop walk only lifts a jump near an entire period.
    internal static Point2d ContinueAcrossSeams(Point2d raw, Point2d previousRaw, Point2d previousLifted, double periodU, double periodV) =>
        new(ContinueAxis(raw.X, previousRaw.X, previousLifted.X, periodU),
            ContinueAxis(raw.Y, previousRaw.Y, previousLifted.Y, periodV));

    private static double ContinueAxis(double value, double previous, double liftedPrevious, double period)
    {
        var jump = value - previous;
        if (period > 0 && Math.Abs(jump) > .9 * period)
            jump -= Math.CopySign(period, jump);
        return liftedPrevious + jump;
    }

    internal static double WrapInto(double parameter, ParameterInterval domain)
    {
        if (domain.Contains(parameter))
            return parameter;

        var period = domain.Length;
        var endpoint = domain.Clamp(parameter);
        var slack = 1e-12 * Math.Max(period, domain.MaximumMagnitude);
        if (Math.Abs(parameter - endpoint) <= slack)
            return endpoint;

        var shifted = parameter - domain.Min;
        var phase = double.IsFinite(shifted)
            ? shifted % period
            : PositiveRemainder(parameter, period) - PositiveRemainder(domain.Min, period);
        return domain.Clamp(domain.Min + (phase < 0 ? phase + period : phase));
    }

    internal static double PositiveRemainder(double value, double period)
    {
        var remainder = value % period;
        return remainder < 0 ? remainder + period : remainder;
    }

    // Covers the image of WrapInto, including the snap strips on both sides of the authored seam.
    internal static IEnumerable<ParameterInterval> CoverWindow(ParameterInterval window, ParameterInterval domain,
        bool snapLikeExtent = false)
    {
        if (domain.Contains(window.Min) && domain.Contains(window.Max))
        {
            yield return window;
            yield break;
        }
        if (window.Min == window.Max)
        {
            yield return new(snapLikeExtent ? domain.Clamp(domain.Wrap(window.Min)) : WrapInto(window.Min, domain));
            yield break;
        }
        var period = domain.Length;
        if (window.Length >= period)
        {
            yield return domain;
            yield break;
        }

        var from = WrapWithoutSnap(window.Min);
        var to = WrapWithoutSnap(window.Max);
        var snap = snapLikeExtent ? 1e-12 : 1e-12 * Math.Max(period, domain.MaximumMagnitude);
        if (window.Min < domain.Min && window.Max >= domain.Min - snap)
            yield return new(domain.Min);
        if (window.Max > domain.Max && window.Min <= domain.Max + snap)
            yield return new(domain.Max);

        var width = from <= to ? to - from : (domain.Max - from) + (to - domain.Min);
        var roundoff = 16 * (double.BitIncrement(1) - 1) * Math.Max(window.MaximumMagnitude, domain.MaximumMagnitude) +
            (snapLikeExtent ? snap : 0);
        if (Math.Abs(width - window.Length) > roundoff || from == to || roundoff >= period)
        {
            // If rounding obscures the seam crossing, the full interval still encloses the image.
            yield return domain;
            yield break;
        }
        if (from <= to)
        {
            yield return new(Math.Max(domain.Min, from - roundoff), Math.Min(domain.Max, to + roundoff));
        }
        else
        {
            yield return new(Math.Max(domain.Min, from - roundoff), domain.Max);
            yield return new(domain.Min, Math.Min(domain.Max, to + roundoff));
        }

        double WrapWithoutSnap(double parameter)
        {
            if (domain.Contains(parameter))
                return parameter;
            var shifted = parameter - domain.Min;
            var remainder = double.IsFinite(shifted) ? PositiveRemainder(shifted, period) :
                PositiveRemainder(PositiveRemainder(parameter, period) - PositiveRemainder(domain.Min, period), period);
            return domain.Clamp(domain.Min + remainder);
        }
    }
}
