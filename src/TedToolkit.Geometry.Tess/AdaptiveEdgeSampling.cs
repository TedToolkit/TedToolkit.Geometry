// Adapts the shared edge bisection in SolidCore's solidcore-tess/src/mesher/edges.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal static class AdaptiveEdgeSampling
{
    internal const int MaxSamples = 20_000;
    private const int MaxDepth = 24;
    private const double QuarterTurn = Math.PI / 2 * (1 + 1e-9);

    internal static EdgeSample[] Sample(BrepEdge edge, BrepTessellationOptions options, Point3d? front, Point3d? back,
        double maximumEdgeLength, int index, bool linear, out BrepEdgeSamplingLimit? limit, EdgeSample[]? anchors = null) =>
        Sample(edge.Curve, edge.Interval, options, front, back, maximumEdgeLength, index, linear, out limit, anchors,
            topologicallyClosed: edge.StartVertex is { } start && edge.EndVertex is { } end ? start == end : null);

    internal static EdgeSample[] SampleCurve(ICurve3d curve, ParameterInterval interval, BrepTessellationOptions options,
        out BrepEdgeSamplingLimit? limit) =>
        Sample(curve, interval, options, null, null, double.PositiveInfinity, 0, false, out limit,
            closedGap: options.ChordTolerance);

    internal static EdgeSample[] AddParameterStations(BrepEdge edge, ReadOnlySpan<EdgeSample> existing,
        SortedSet<double> parameters, int index)
    {
        if (existing.Length > MaxSamples || parameters.Count > MaxSamples)
            throw new NotSupportedException($"Guide stations exceed the node limit of edge {index}.");
        var merged = new SortedDictionary<double, EdgeSample>();
        foreach (var sample in existing)
            if (!merged.TryAdd(sample.Parameter, sample))
                throw new NotSupportedException($"Edge {index} has indistinguishable source sample parameters.");
        foreach (var parameter in parameters)
        {
            if (!double.IsFinite(parameter) || !edge.Interval.Contains(parameter))
                throw new NotSupportedException($"A guide station is outside the modeled interval of edge {index}.");
            if (merged.ContainsKey(parameter))
                continue;
            if (merged.Count >= MaxSamples)
                throw new NotSupportedException($"Guide stations exceed the node limit of edge {index}.");
            var fraction = (parameter - edge.Interval.Min) / edge.Interval.Length;
            var point = edge.Curve.Evaluate(parameter);
            if (!point.IsFinite)
                throw new ArithmeticException($"A guide station of edge {index} has no finite point.");
            merged.Add(parameter, new(fraction, parameter, point));
        }
        var samples = merged.Values.ToArray();
        for (var i = 1; i < samples.Length; i++)
            if (!(samples[i - 1].Fraction < samples[i].Fraction))
                throw new NotSupportedException($"Two guide stations of edge {index} cannot be distinguished in its trim chart.");
        return samples;
    }

    private static EdgeSample[] Sample(ICurve3d curve, ParameterInterval interval, BrepTessellationOptions options,
        Point3d? front, Point3d? back, double maximumEdgeLength, int index, bool linear,
        out BrepEdgeSamplingLimit? limit, EdgeSample[]? anchors = null, double? closedGap = null, bool? topologicallyClosed = null)
    {
        if (!(double.IsFinite(interval.Length) && interval.Length > 0))
            throw new ArgumentException($"Edge {index} requires a finite increasing interval.", nameof(interval));
        var field = options.MaximumEdgeLengthAt;
        LineSegment3d? line = null;
        var pending = new Stack<Span>();
        var cause = EdgeSamplingLimitReason.None;
        limit = null;
        EdgeSample first;
        EdgeSample end;
        if (anchors is not null || linear)
        {
            var prepared = anchors ?? SampleLine(interval, front ?? At(0).Point, back ?? At(1).Point, maximumEdgeLength,
                options.ChordTolerance, index, out limit);
            if (field is null)
                return prepared;
            first = prepared[0];
            end = prepared[^1];
            if (linear)
                line = new(first.Point, end.Point);
            cause = limit?.Reason ?? EdgeSamplingLimitReason.None;
            for (var i = prepared.Length - 2; i >= 0; i--)
                pending.Push(new(prepared[i], prepared[i + 1], null, 0));
        }
        else
        {
            first = At(0);
            end = At(1);
            // SolidCore starts a B-rep edge in four spans when both endpoint IDs refer to the same vertex.
            var closed = closedGap is double gap ? first.Point.OffsetFrom(end.Point).Length <= gap
                : topologicallyClosed ?? ((front ?? first.Point) == (back ?? end.Point));
            var initial = closed ? 4 : 1;
            var finish = end;
            for (var i = initial - 1; i >= 0; i--)
            {
                var start = i == 0 ? first : At(i / (double)initial);
                if (start.Parameter >= finish.Parameter)
                    throw new ArithmeticException($"The initial sampling parameters of edge {index} cannot be separated.");
                pending.Push(new(start, finish, null, 0));
                finish = start;
            }
        }

        var accepted = new List<EdgeSample> { first with { Point = front ?? first.Point } };
        var worstSag = 0d;
        var worstRatio = 0d;
        while (pending.TryPop(out var span))
        {
            var a = span.Start;
            var b = span.End;
            var middle = span.Middle ?? At((a.Fraction + b.Fraction) * .5);
            var side = b.Point.OffsetFrom(a.Point);
            var length = side.Length;
            if (!double.IsFinite(length))
                throw new ArithmeticException($"A chord length of edge {index} is nonfinite.");
            var unit = length > 0 ? side.Divide(length) : default;
            var local = SurfaceMeshSizing.Local(maximumEdgeLength, field, a.Point.Midpoint(b.Point));
            var ratio = length / local / (1 + 1e-9);
            var sag = 0d;
            EdgeSample? firstQuarter = null;
            EdgeSample? lastQuarter = null;
            if (!linear)
            {
                var q1 = At((a.Fraction + middle.Fraction) * .5);
                var q3 = At((middle.Fraction + b.Fraction) * .5);
                firstQuarter = q1;
                lastQuarter = q3;
                sag = Math.Max(DistanceToChord(q1.Point), Math.Max(DistanceToChord(middle.Point), DistanceToChord(q3.Point)));
                var bend = Turn(a.Point, middle.Point, b.Point);
                ratio = Math.Max(ratio, Math.Max(sag / options.ChordTolerance, bend / QuarterTurn));
                if (options.FacetAngleRadians is double angle && sag > options.ChordTolerance * .001)
                    ratio = Math.Max(ratio, bend / angle);
            }
            if (!double.IsFinite(sag) || double.IsNaN(ratio))
                throw new ArithmeticException($"The sampling error of edge {index} cannot be evaluated.");
            if (ratio > 1)
            {
                var bound = EdgeSamplingLimitReason.None;
                if (span.Depth >= MaxDepth)
                    bound |= EdgeSamplingLimitReason.Depth;
                // The current span still contributes its end, so this interval limit allows one more node.
                if (accepted.Count + pending.Count >= MaxSamples)
                    bound |= EdgeSamplingLimitReason.SampleCount;
                if (middle.Parameter <= a.Parameter || middle.Parameter >= b.Parameter ||
                    linear && (middle.Point == a.Point || middle.Point == b.Point))
                    bound |= EdgeSamplingLimitReason.ParameterResolution;
                if (bound == EdgeSamplingLimitReason.None)
                {
                    pending.Push(new(middle, b, lastQuarter, span.Depth + 1));
                    pending.Push(new(a, middle, firstQuarter, span.Depth + 1));
                    continue;
                }
                cause |= bound;
            }
            worstSag = Math.Max(worstSag, sag);
            worstRatio = Math.Max(worstRatio, ratio);
            accepted.Add(b);

            double DistanceToChord(Point3d point)
            {
                var offset = point.OffsetFrom(a.Point);
                if (length == 0)
                    return offset.Length;
                var along = Math.Clamp(offset.Dot(unit), 0, length);
                return offset.Subtract(unit.Scale(along)).Length;
            }
        }

        accepted[^1] = end with { Point = back ?? end.Point };
        limit = cause != EdgeSamplingLimitReason.None
            ? new(index, cause, worstSag, worstRatio) { ChordTolerance = options.ChordTolerance }
            : null;
        return [.. accepted];

        EdgeSample At(double fraction)
        {
            var parameter = interval.Evaluate(fraction);
            var point = line is { } segment ? segment.Evaluate(fraction)
                : curve.Evaluate(parameter, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!point.IsFinite)
                throw new ArithmeticException($"Edge {index} has a nonfinite point at parameter {parameter:R}.");
            return new(fraction, parameter, point);
        }
    }

    private static EdgeSample[] SampleLine(ParameterInterval interval, Point3d start, Point3d end, double maximumEdgeLength,
        double chordTolerance, int index, out BrepEdgeSamplingLimit? limit)
    {
        var length = end.OffsetFrom(start).Length;
        if (!double.IsFinite(length))
            throw new ArithmeticException($"The length of edge {index} is nonfinite.");
        var needed = Math.Max(1, Math.Ceiling(length / maximumEdgeLength));
        var count = (int)Math.Min(needed, MaxSamples - 1);
        var cause = needed > count ? EdgeSamplingLimitReason.SampleCount : EdgeSamplingLimitReason.None;
        var result = new List<EdgeSample>(count + 1) { new(0, interval.Min, start) };
        var line = new LineSegment3d(start, end);
        var longest = 0d;
        for (var i = 1; i < count; i++)
        {
            var fraction = i / (double)count;
            var parameter = interval.Evaluate(fraction);
            var point = line.Evaluate(fraction);
            if (parameter <= result[^1].Parameter || parameter >= interval.Max || point == result[^1].Point || point == end)
            {
                cause |= EdgeSamplingLimitReason.ParameterResolution;
                continue;
            }
            Append(new(fraction, parameter, point));
        }
        Append(new(1, interval.Max, end));

        var ratio = longest / maximumEdgeLength;
        if (ratio > 1 + 1e-9 && cause == EdgeSamplingLimitReason.None)
            cause = EdgeSamplingLimitReason.ParameterResolution;
        limit = ratio > 1 + 1e-9 ? new(index, cause, 0, ratio) { ChordTolerance = chordTolerance } : null;
        return [.. result];

        void Append(EdgeSample sample)
        {
            longest = Math.Max(longest, sample.Point.OffsetFrom(result[^1].Point).Length);
            result.Add(sample);
        }
    }

    internal static double Turn(Point3d start, Point3d middle, Point3d end) =>
        middle.OffsetFrom(start).TryNormalizeDirection(out var a) && end.OffsetFrom(middle).TryNormalizeDirection(out var b)
            ? 2 * a.AngleTo(b) : 0;

    internal readonly record struct EdgeSample(double Fraction, double Parameter, Point3d Point, bool IsSnapped = false);
    private readonly record struct Span(EdgeSample Start, EdgeSample End, EdgeSample? Middle, int Depth);
}
