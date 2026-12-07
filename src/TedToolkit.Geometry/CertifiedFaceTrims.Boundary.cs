namespace TedToolkit.Geometry;

internal sealed partial class CertifiedFaceTrims
{
    internal Bounds2d? FindBoundaryPoint(Point2d target, Bounds2d window, Bounds2d support)
    {
        Bounds2d? best = null;
        var distance = double.PositiveInfinity;
        foreach (var loop in _loops)
        foreach (var segment in loop)
        {
            if (segment.Controls is not { } controls || !segment.MayMeet(window) ||
                Distance(segment.Bounds.Clamp(target), target) > distance)
                continue;
            Offer(segment.Start.Bounds);
            Offer(segment.End.Bounds);
            var start = segment.Start.Bounds.Midpoint;
            var end = segment.End.Bounds.Midpoint;
            var dx = end.X - start.X;
            var dy = end.Y - start.Y;
            var length = double.Hypot(dx, dy);
            if (!(length > 0 && double.IsFinite(length)))
                continue;
            var fraction = Math.Clamp(((target.X - start.X) * (dx / length) +
                (target.Y - start.Y) * (dy / length)) / length, 0, 1);
            if (fraction > 0 && fraction < 1)
                Offer(ReadAt(controls, fraction).Bounds);
        }
        return best;

        void Offer(Bounds2d candidate)
        {
            if (!support.Contains(candidate.Min) || !support.Contains(candidate.Max) || !Touches(window, candidate))
                return;
            var gap = Distance(candidate.Midpoint, target);
            if (gap < distance)
            {
                distance = gap;
                best = candidate;
            }
        }
    }

    private static EnclosedPoint ReadAt(RoundedSplineControl[] controls, double fraction)
    {
        Span<RoundedSplineControl> work = controls.Length <= 64
            ? stackalloc RoundedSplineControl[controls.Length] : new RoundedSplineControl[controls.Length];
        controls.CopyTo(work);
        for (var count = work.Length - 1; count > 0; count--)
            for (var i = 0; i < count; i++)
                work[i] = RoundedSplineControl.Blend(work[i], work[i + 1], fraction);
        return Project(work[0]);
    }

    private static double Distance(Point2d first, Point2d second) =>
        double.Hypot(first.X - second.X, first.Y - second.Y);
}
