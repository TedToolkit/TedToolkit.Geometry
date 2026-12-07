// Adapts closed_turn and within_closed_turn for rolling-ball contacts in SolidCore.

namespace TedToolkit.Geometry;

internal sealed partial record OffsetBasisExtension
{
    internal OffsetBasisExtension PrepareContact(Point2d point)
    {
        if (ActiveDomain.Contains(point))
            return this;
        // Growing a repeated circular generator beyond this interval makes
        // another copy of the same contact. The rail end uses one copy.
        var u = LimitTarget(point.X, true);
        var v = LimitTarget(point.Y, false);
        return Prepare(new Bounds2d(new Point2d(u, v)), OffsetBasisExtensionMode.ContinueAnalytically);
    }

    private double LimitTarget(double value, bool alongU) =>
        Analytic?.ContactLimit(SourceDomain, alongU) is { Wrap: false } limit ? limit.Interval.Clamp(value) : value;

    internal Point2d ConstrainContact(Point2d point) => new(ConstrainContact(point.X, true), ConstrainContact(point.Y, false));

    private double ConstrainContact(double value, bool alongU)
    {
        var active = alongU ? ActiveDomain.U : ActiveDomain.V;
        if (Analytic?.ContactLimit(SourceDomain, alongU) is not { } limit)
            return WrapDomain(alongU) is { } periodic ? active.Clamp(periodic.Wrap(value)) : active.Clamp(value);

        var closed = limit.Interval;
        var slack = 1e-12 * (1 + closed.Length);
        if (active.Min <= closed.Min + slack && active.Max >= closed.Max - slack)
            return active.Clamp(limit.Wrap ? closed.Clamp(closed.Wrap(value)) : closed.Clamp(value));
        return active.TryIntersect(closed, out var overlap) ? overlap.Clamp(value) : active.Clamp(value);
    }
}
