// Adapts topology.rs::open_conic and topology/swept.rs::hyperbola_spline in SolidCore's STEP reader. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaximumOpenConicSpan = 64;

    private static StepEdgeCurve BoundOpenConic(ulong id, StepVertex start, StepVertex end, bool sameSense,
        Func<Point3d, double> parameterOf, Func<ParameterInterval, BSplineCurve> spline)
    {
        if (start.Point == end.Point)
            throw new StepGeometryException(id, "An edge on an open conic cannot be closed.");
        var first = parameterOf(start.Point);
        var last = parameterOf(end.Point);
        var interval = new ParameterInterval(first, last);
        if (!(interval.Length > 1e-12 * (1 + Math.Max(Math.Abs(first), Math.Abs(last)))))
            throw new StepGeometryException(id, "The open conic edge has an empty interval.");
        if (interval.Length > MaximumOpenConicSpan)
            throw new NotSupportedException($"STEP edge #{id} spans more than {MaximumOpenConicSpan} open conic parameter units.");
        var reversed = first > last;
        return new(id, spline(interval), interval, reversed ? end : start, reversed ? start : end, reversed, sameSense == reversed);
    }

    private static Frame3d MoveOpenConicFrame(ulong id, Frame3d frame, Transform3d transform)
    {
        if (!Frame3d.TryCreate(transform.Transform(frame.Origin), transform.Transform(frame.XAxis),
                transform.Transform(frame.YAxis), out var mapped))
            throw new StepGeometryException(id, "The moved open conic frame is degenerate.");
        return mapped;
    }

    private static BSplineCurve HyperbolaSpline(Hyperbola3d hyperbola, ParameterInterval interval)
    {
        var pieces = Math.Clamp((int)Math.Ceiling(interval.Length), 1, MaximumOpenConicSpan);
        var points = new Point3d[2 * pieces + 1];
        var weights = new double[points.Length];
        var knots = new double[points.Length + 3];
        knots.AsSpan(0, 3).Fill(interval.Min);
        var first = interval.Min;
        for (var i = 0; i < pieces; i++)
        {
            var last = interval.Evaluate((i + 1d) / pieces);
            var span = hyperbola.WithDomain(new(first, last)).ToBSplineCurve();
            span.ControlPoints.CopyTo(points.AsSpan(2 * i));
            span.Weights.CopyTo(weights.AsSpan(2 * i));
            knots[2 * i + 3] = knots[2 * i + 4] = last;
            first = last;
        }
        knots[^1] = interval.Max;
        return BSplineCurve.FromControlNet(2, points, knots, weights);
    }
}
