// Follows the periodic parameter conventions in SolidCore's solidcore-tess/src/mesher/seam.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal readonly record struct PeriodicFaceChart(double UPeriod, double VPeriod)
{
    internal static PeriodicFaceChart FromSurface(BSplineSurface surface)
    {
        var (u, v) = SplineClosure.GetClosedAxes(surface);
        var domain = surface.ActiveSurfaceBounds;
        return new(u ? domain.U.Length : 0, v ? domain.V.Length : 0);
    }

    internal Point2d Wrap(Point2d point, Bounds2d domain) => new(Wrap(point.X, domain.U, UPeriod), Wrap(point.Y, domain.V, VPeriod));

    internal Point2d TrimShift(Point2d start, Point2d previous) =>
        new(WholePeriods(previous.X - start.X, UPeriod), WholePeriods(previous.Y - start.Y, VPeriod));

    internal Point2d Winding(Point2d start, Point2d last, Point2d end) =>
        new(Winding(start.X, last.X, end.X, UPeriod), Winding(start.Y, last.Y, end.Y, VPeriod));

    internal static double NearestCopy(double value, double hint, double period) => period == 0
        ? value : value + Math.Round((hint - value) / period, MidpointRounding.AwayFromZero) * period;

    private static double Winding(double start, double last, double end, double period)
    {
        if (period == 0)
            return 0;
        var difference = end - start;
        var authored = period * Math.Round(difference / period, MidpointRounding.AwayFromZero);
        // The authored endpoint can be distinctly lifted, even when there are few samples.
        if (Math.Abs(difference - authored) <= period * 1e-9)
            return authored;
        return period * Math.Round((last - start) / period, MidpointRounding.AwayFromZero);
    }

    private static double WholePeriods(double difference, double period)
    {
        if (period == 0)
            return 0;
        var shift = Math.Round(difference / period, MidpointRounding.AwayFromZero) * period;
        return Math.Abs(shift - difference) <= period * 1e-9 ? shift : 0;
    }

    private static double Wrap(double value, ParameterInterval domain, double period)
    {
        if (period == 0 || !double.IsFinite(value) || (value >= domain.Min && value <= domain.Max))
            return value;
        var allowance = 16 * (double.BitIncrement(1) - 1) *
            Math.Max(domain.Length, Math.Max(Math.Abs(domain.Min), Math.Abs(domain.Max)));
        if (value >= domain.Min - allowance && value <= domain.Max + allowance)
            return domain.Clamp(value);
        var remainder = (value - domain.Min) % period;
        return domain.Clamp(domain.Min + (remainder < 0 ? remainder + period : remainder));
    }
}
