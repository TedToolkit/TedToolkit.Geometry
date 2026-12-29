// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified fit of kept offset runs in SolidCraft's crates/sketch/src/freeform_offset/trim.rs.

namespace TedToolkit.Geometry.Sketch;

internal sealed record SketchOffsetChainPlan(SketchOffsetChainPlan.Path[] Paths, bool Closed, int CrossingCount)
{
    private const double FitTolerance = SketchCertifiedOffset.Tolerance - SketchOffsetChainSource.TailTolerance;
    private const double Sliver = 1e-6;

    internal sealed record Part(Point2d[] Sites, PlanarFitSpan[]? Cubics, bool Periodic = false, Point2d Center = default, double Sweep = 0)
    {
        public bool IsArc => Cubics is null;
        public bool IsSegment { get; init; }
    }

    internal sealed record Path(Part[] Parts, int StartCrossing, int EndCrossing, bool Seam);

    private readonly record struct Range(int Piece, double From, double To);
    private readonly record struct Restricted(int Piece, SketchOffsetBezier Curve);

    public static SketchOffsetChainPlan? Build(SketchSolveRequest2d source, ReadOnlySpan<SketchOffsetSource2d> order,
        double distance, CancellationToken cancellationToken, bool preserveForms = false)
    {
        try
        {
            var raw = SketchOffsetChainSource.Build(source, order, distance, cancellationToken);
            if (raw is null || SketchOffsetChainTrimming.FindRuns(raw, cancellationToken) is not { } trimmed)
                return null;
            var work = SketchCertifiedOffset.MaximumWork;
            var paths = new Path[trimmed.Runs.Length];
            for (var index = 0; index < paths.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var path = FitPath(raw, trimmed.Runs[index], trimmed.Crossings, ref work, cancellationToken, preserveForms);
                if (path is null)
                    return null;
                paths[index] = path;
            }
            var plan = new SketchOffsetChainPlan(paths, raw.Closed, trimmed.Crossings.Length);
            return SketchOffsetChainSimplicity.Verify(plan, cancellationToken) ? plan : null;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static Path? FitPath(SketchOffsetChainSource raw, SketchOffsetChainTrimming.Run run,
        SketchOffsetChainTrimming.Crossing[] crossings, ref int remaining, CancellationToken cancellationToken, bool preserveForms)
    {
        var ranges = new List<Range>();
        for (var u = run.From; u < run.To - 1e-12;)
        {
            var floor = Math.Floor(u);
            var end = Math.Min(floor + 1, run.To);
            ranges.Add(new((int)floor % raw.Span, u - floor, end - floor));
            u = end;
        }
        if (ranges.Count > 1 && CanDrop(ranges[0], ranges[1]))
            ranges.RemoveAt(0);
        if (ranges.Count > 1 && CanDrop(ranges[^1], ranges[^2]))
            ranges.RemoveAt(ranges.Count - 1);
        if (ranges.Count == 0)
            return null;

        var output = new List<Part>();
        var first = run.StartCrossing >= 0 ? crossings[run.StartCrossing].Position : raw.At(run.From);
        var last = run.Seam ? first : run.EndCrossing >= 0 ? crossings[run.EndCrossing].Position : raw.At(run.To);
        var node = first;
        for (var start = 0; start < ranges.Count;)
        {
            var range = ranges[start];
            var piece = raw.Pieces[range.Piece];
            var end = start + 1;
            if (!piece.IsCorner)
                while (end < ranges.Count && !raw.Pieces[ranges[end].Piece].IsCorner &&
                    (!preserveForms || !piece.Kind.Line && raw.Pieces[ranges[end].Piece].Kind == piece.Kind))
                    end++;

            var next = end == ranges.Count ? last : raw.Pieces[ranges[end].Piece].At(ranges[end].From, raw.Distance);
            if (preserveForms && end < ranges.Count && !piece.IsCorner && !raw.Pieces[ranges[end].Piece].IsCorner)
            {
                var prior = ranges[end - 1];
                next = SketchOffsetChainTrimming.Midpoint(raw.Pieces[prior.Piece].At(prior.To, raw.Distance), next);
            }
            if (!Valid(node) || !Valid(next))
                return null;
            if (piece.IsCorner)
            {
                var sweep = piece.Sweep * (range.To - range.From);
                if (!Valid(piece.Center) || Math.Abs(node.DistanceTo(piece.Center) - next.DistanceTo(piece.Center)) > 1e-7 ||
                    !(Math.Abs(sweep) > 1e-10))
                    return null;
                output.Add(new([node, next], null, Center: piece.Center, Sweep: sweep));
            }
            else if (preserveForms && ExactRun(raw, ranges, start, end, node, next) is { } exact)
                output.Add(exact);
            else
            {
                var periodic = run.Seam && start == 0 && end == ranges.Count;
                var spline = FitSpline(raw, ranges.GetRange(start, end - start), node, next, periodic, ref remaining, cancellationToken);
                if (spline is null)
                    return null;
                output.Add(spline);
            }
            node = next;
            start = end;
        }
        return new(output.ToArray(), run.StartCrossing, run.EndCrossing, run.Seam);

        bool CanDrop(Range tip, Range neighbor) =>
            tip.To - tip.From < Sliver && !raw.Pieces[tip.Piece].IsCorner && !raw.Pieces[neighbor.Piece].IsCorner;
    }

    // trim.rs::exact_run uses the rounding allowance of the sketch, not
    // the spline fit tolerance. An uncertain role goes through certification.
    private static Part? ExactRun(SketchOffsetChainSource raw, List<Range> ranges, int start, int end,
        Point2d first, Point2d last)
    {
        var firstPiece = raw.Pieces[ranges[start].Piece];
        var kind = firstPiece.Kind;
        var rounding = 1e-9 * (1 + Math.Max(first.DistanceTo(default), last.DistanceTo(default)));
        var chord = last.OffsetFrom(first);
        if (!(chord.Length > 1e3 * rounding))
            return null;
        if (kind.Line)
        {
            var a = firstPiece.At(0, raw.Distance);
            var b = firstPiece.At(1, raw.Distance);
            if (!b.OffsetFrom(a).TryUnitize(out var along) || chord.Dot(along) <= 0 ||
                Math.Abs(first.OffsetFrom(a).Cross(along)) > rounding || Math.Abs(last.OffsetFrom(a).Cross(along)) > rounding)
                return null;

            // Certify simplicity on the straight interval itself. Its cubic
            // representation is only used during the span pair checks.
            var line = new Line2d(first, chord);
            PlanarFitSpan proof = new(first, line.Evaluate(1d / 3), line.Evaluate(2d / 3), last, chord.Length);
            return new([first, last], [proof]) { IsSegment = true };
        }
        if (kind.SignedRadius == 0)
            return null;
        var center = kind.Center;
        var radius = Math.Abs(kind.SignedRadius) - Math.CopySign(1, kind.SignedRadius) * raw.Distance;
        var from = first.OffsetFrom(center);
        var to = last.OffsetFrom(center);
        if (!(radius > 1e3 * rounding) || Math.Abs(from.Length - radius) > rounding || Math.Abs(to.Length - radius) > rounding)
            return null;
        var sweep = Math.Atan2(from.Cross(to), from.Dot(to));
        if (kind.SignedRadius > 0 && sweep <= 0)
            sweep += Math.Tau;
        else if (kind.SignedRadius < 0 && sweep >= 0)
            sweep -= Math.Tau;
        var turned = 0d;
        for (var i = start; i < end; i++)
        {
            var range = ranges[i];
            var piece = raw.Pieces[range.Piece];
            var p = piece.Foot(0).OffsetFrom(center);
            var q = piece.Foot(1).OffsetFrom(center);
            turned += Math.Abs(Math.Atan2(p.Cross(q), p.Dot(q))) * (range.To - range.From);
        }
        return Math.Abs(Math.Abs(sweep) - turned) < .5 ? new([first, last], null, Center: center, Sweep: sweep) : null;
    }

    private static Part? FitSpline(SketchOffsetChainSource raw, List<Range> run, Point2d first, Point2d last,
        bool periodic, ref int work, CancellationToken cancellationToken)
    {
        var spans = new List<Restricted>();
        foreach (var range in run)
        {
            var net = SketchOffsetBezier.FromExactSpan(raw.Pieces[range.Piece].Curve!, first);
            if (range.To < 1)
                net = net.Split(range.To).Left;
            if (range.From > 0)
                net = net.Split(range.From / range.To).Right;
            var (left, right) = net.Split(.5);
            if (periodic && run.Count == 1)
            {
                var (a, b) = left.Split(.5);
                var (c, d) = right.Split(.5);
                spans.AddRange([new(range.Piece, a), new(range.Piece, b), new(range.Piece, c), new(range.Piece, d)]);
            }
            else
            {
                spans.Add(new(range.Piece, left));
                spans.Add(new(range.Piece, right));
            }
        }

        for (var attempt = 0; attempt < 32 && spans.Count + 1 <= SketchCertifiedOffset.MaximumNodes && work > 0; attempt++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sites = new Point2d[spans.Count + 1];
            sites[0] = first;
            for (var index = 0; index + 1 < spans.Count; index++)
            {
                var span = spans[index];
                var end = World(span.Curve.NormalSite(true, raw.Distance));
                var next = spans[index + 1];
                sites[index + 1] = span.Piece == next.Piece ? end :
                    SketchOffsetChainTrimming.Midpoint(end, World(next.Curve.NormalSite(false, raw.Distance)));
            }
            sites[^1] = last;
            if (!sites.All(Valid))
                return null;

            PlanarFitSpan[] fit;
            try
            {
                fit = PlanarSplineFits.FitBezierSpans(sites, periodic ? PlanarFitMode.Periodic : PlanarFitMode.Natural);
            }
            catch (ArgumentException)
            {
                return null;
            }
            if (fit.Length != spans.Count)
                return null;
            var failures = new bool[spans.Count];
            var failureCount = 0;
            for (var index = 0; index < spans.Count; index++)
            {
                if (!SketchCertifiedOffset.CertifySpan(spans[index].Curve, SketchOffsetBezier.FromFit(fit[index], first),
                    raw.Distance, FitTolerance, ref work, cancellationToken))
                {
                    failures[index] = true;
                    failureCount++;
                }
                if (work == 0)
                    return null;
            }
            if (failureCount == 0)
                return new(sites, fit, periodic);

            var refined = new List<Restricted>(spans.Count + failureCount);
            for (var index = 0; index < spans.Count; index++)
            {
                var span = spans[index];
                if (!failures[index])
                {
                    refined.Add(span);
                    continue;
                }
                var (left, right) = span.Curve.Split(.5);
                refined.Add(new(span.Piece, left));
                refined.Add(new(span.Piece, right));
            }
            spans = refined;
        }
        return null;

        Point2d World(SketchOffsetVectorBounds local)
        {
            var point = local.Midpoint;
            return new(first.X + point.X, first.Y + point.Y);
        }
    }

    private static bool Valid(Point2d point) => Math.Abs(point.X) <= 1e9 && Math.Abs(point.Y) <= 1e9;
}
