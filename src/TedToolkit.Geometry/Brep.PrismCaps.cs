using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PrismLoop(PlanarProfileLoop Profile, Interval Area, double Length);
    private sealed record PrismCapBoundary(PrismLoop[] Loops, Dictionary<BrepEdgeId, PlanarProfileSegment[]> Edges);

    private PrismCapBoundary? ReadPrismCap(PrismCap cap, PlanarProfileEdgeReader reader, double tolerance,
        CancellationToken cancellationToken)
    {
        var face = GetFace(cap.Use.Face);
        if (face.Loops.IsEmpty || face.Loops.Length > MaximumPrismSegments)
            return null;
        var loops = new PrismLoop[face.Loops.Length];
        var edges = new Dictionary<BrepEdgeId, PlanarProfileSegment[]>();
        var total = 0;
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = face.Loops[i];
            var segments = new List<PlanarProfileSegment>();
            var length = 0d;
            var area = (Interval)0;
            Point3d first = default, previous = default;
            var count = GetLoop(loop).Edges.Length;
            for (var j = 0; j < count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var use = GetLoopEdgeUse(cap.Use, loop, j);
                var edge = GetEdge(use.Edge);
                if (GetPrismEndpoints(edge) is not { } points)
                    return null;
                if (use.IsReversed)
                    points = (points.End, points.Start);
                if (j == 0)
                    first = points.Start;
                else if (points.Start.OffsetFrom(previous).Length > 2 * tolerance)
                    return null;
                previous = points.End;
                var read = reader.Read(edge, use.IsReversed, points.Start, points.End, tolerance, splitFreeFormSpans: false);
                total += read.Length;
                if (total > MaximumPrismSegments || !edges.TryAdd(use.Edge, read))
                    return null;
                foreach (var segment in read)
                {
                    if (segment is not (ProfileLine or ProfileArc))
                        return null;
                    var traceLength = PrismSegmentLength(segment);
                    var extra = segment is ProfileArc arc ? arc.Center.OffsetFrom(default).Length + arc.Radius : 0;
                    var scale = traceLength + segment.Start.OffsetFrom(default).Length +
                        segment.End.OffsetFrom(default).Length + extra;
                    var term = PlanarProfileArea.Term(segment);
                    var error = 8 * tolerance * scale + 64 * tolerance * tolerance + term.ErrorBound +
                        1024 * PrismRoundoff * (1 + scale * scale);
                    if (!(double.IsFinite(term.Value) && double.IsFinite(error)))
                        return null;
                    area += Interval.Outward(term.Value - error, term.Value + error);
                    length += traceLength;
                    segments.Add(segment);
                }
            }
            var profile = new PlanarProfileLoop([.. segments]);
            if (first.OffsetFrom(previous).Length > 2 * tolerance || !profile.IsClosed(2 * tolerance) ||
                !(area.Low > 0 || area.High < 0))
                return null;
            loops[i] = new(profile, area, length);
        }
        return new(loops, edges);
    }

    private static PlanarProfileRegion? PrismRegion(PrismLoop[] loops, bool reverse)
    {
        PlanarProfileLoop? outer = null;
        var holes = new List<PlanarProfileLoop>();
        foreach (var loop in loops)
        {
            var profile = reverse ? loop.Profile.Reverse() : loop.Profile;
            if ((loop.Area.Low > 0) != reverse)
            {
                if (outer is not null)
                    return null;
                outer = profile;
            }
            else
                holes.Add(profile);
        }
        return outer is null ? null : new(outer, [.. holes]);
    }

    private static bool? MatchPrismRegions(PlanarProfileRegion a, PlanarProfileRegion b, double tolerance, ref int work)
    {
        if (a.Holes.Length != b.Holes.Length)
            return false;
        var outer = MatchPrismSegments(a.Outer.Segments.AsSpan(), b.Outer.Segments.AsSpan(), tolerance, ref work);
        if (outer != true)
            return outer;
        var used = new bool[b.Holes.Length];
        foreach (var hole in a.Holes)
        {
            var match = -1;
            for (var i = 0; i < b.Holes.Length; i++)
            {
                if (used[i])
                    continue;
                var same = MatchPrismSegments(hole.Segments.AsSpan(), b.Holes[i].Segments.AsSpan(), tolerance, ref work);
                if (same == false)
                    continue;
                if (same is null || match >= 0)
                    return null;
                match = i;
            }
            if (match < 0)
                return false;
            used[match] = true;
        }
        return true;
    }

    private static (Point2d Center, double Radius)? PrismCircle(ReadOnlySpan<PlanarProfileSegment> segments, double tolerance)
    {
        if (segments.IsEmpty || segments[0] is not ProfileArc first)
            return null;
        var angle = 0d;
        foreach (var segment in segments)
        {
            if (segment is not ProfileArc arc || arc.Center.DistanceTo(first.Center) > tolerance ||
                Math.Abs(arc.Radius - first.Radius) > tolerance || arc.SweepRadians * first.SweepRadians <= 0)
                return null;
            angle += arc.SweepRadians;
        }
        return Math.Abs(Math.Abs(angle) - Math.Tau) * first.Radius <= tolerance ? (first.Center, first.Radius) : null;
    }

    private static bool? MatchPrismSegments(ReadOnlySpan<PlanarProfileSegment> a, ReadOnlySpan<PlanarProfileSegment> b,
        double tolerance, ref int work)
    {
        if (!ChargePrismWork(ref work, a.Length + b.Length))
            return null;
        if (PrismCircle(a, tolerance) is { } first && PrismCircle(b, tolerance) is { } second)
            return first.Center.DistanceTo(second.Center) + Math.Abs(first.Radius - second.Radius) <= tolerance;
        if (a.Length != b.Length)
            return false;
        if (!ChargePrismWork(ref work, (long)a.Length * b.Length))
            return null;
        var used = new bool[b.Length];
        foreach (var segment in a)
        {
            var match = -1;
            for (var i = 0; i < b.Length; i++)
            {
                if (used[i] || !SamePrismSegment(segment, b[i], tolerance))
                    continue;
                if (match >= 0)
                    return null;
                match = i;
            }
            if (match < 0)
                return false;
            used[match] = true;
        }
        return true;
    }

    private static bool SamePrismSegment(PlanarProfileSegment a, PlanarProfileSegment b, double tolerance)
    {
        if (a is ProfileLine x && b is ProfileLine y)
            return x.Start.DistanceTo(y.Start) <= tolerance && x.End.DistanceTo(y.End) <= tolerance ||
                x.Start.DistanceTo(y.End) <= tolerance && x.End.DistanceTo(y.Start) <= tolerance;
        if (a is not ProfileArc p || b is not ProfileArc q || p.Center.DistanceTo(q.Center) > tolerance ||
            Math.Abs(p.Radius - q.Radius) > tolerance ||
            Math.Abs(Math.Abs(p.SweepRadians) - Math.Abs(q.SweepRadians)) * p.Radius > tolerance)
            return false;
        var reversed = Math.Sign(p.SweepRadians) != Math.Sign(q.SweepRadians);
        var qStart = reversed ? q.End : q.Start;
        return p.Start.DistanceTo(qStart) <= tolerance && p.Evaluate(.5).DistanceTo(q.Evaluate(.5)) <= tolerance;
    }

    private static bool HasSeparatedPrismMaterial(PlanarProfileRegion region, double clearance, ref int work)
    {
        var outer = region.Outer.Segments;
        var round = PrismCircle(outer.AsSpan(), clearance);
        if (round is null)
        {
            if (!ChargePrismWork(ref work, (long)outer.Length * outer.Length) || outer.Any(segment => segment is not ProfileLine))
                return false;
            var turn = 0d;
            var turningError = 0d;
            for (var i = 0; i < outer.Length; i++)
            {
                var edge = outer[i];
                var next = outer[(i + 1) % outer.Length];
                var direction = edge.End.OffsetFrom(edge.Start);
                var after = next.End.OffsetFrom(next.Start);
                var length = direction.Length;
                if (length <= clearance)
                    return false;
                for (var j = 0; j < outer.Length; j++)
                {
                    var offset = outer[j].Start.OffsetFrom(edge.Start);
                    if (i != j && (offset.Length <= clearance || direction.Cross(offset) < -clearance * length))
                        return false;
                }
                turn += Math.Atan2(direction.Cross(after), direction.Dot(after));
                turningError += 8 * clearance / length + 256 * PrismRoundoff;
            }
            if (turningError > 1e-3 || Math.Abs(turn - Math.Tau) > turningError)
                return false;
        }

        var holes = new List<(Point2d Center, double Radius)>();
        foreach (var hole in region.Holes)
        {
            if (PrismCircle(hole.Segments.AsSpan(), clearance) is not { } circle)
                return false;
            if (round is { } outline)
            {
                if (circle.Center.DistanceTo(outline.Center) + circle.Radius + clearance >= outline.Radius)
                    return false;
            }
            else
            {
                if (!ChargePrismWork(ref work, outer.Length))
                    return false;
                foreach (var line in outer)
                {
                    var d = line.End.OffsetFrom(line.Start);
                    if (d.Cross(circle.Center.OffsetFrom(line.Start)) / d.Length <= circle.Radius + clearance)
                        return false;
                }
            }
            if (!ChargePrismWork(ref work, holes.Count) ||
                holes.Any(other => circle.Center.DistanceTo(other.Center) <= circle.Radius + other.Radius + clearance))
                return false;
            holes.Add(circle);
        }
        return true;
    }

    private static bool ChargePrismWork(ref int work, long amount)
    {
        if (amount > work)
            return false;
        work -= (int)amount;
        return true;
    }

    private static double PrismSegmentLength(PlanarProfileSegment segment) => segment is ProfileArc arc
        ? arc.Radius * Math.Abs(arc.SweepRadians) : segment.Start.DistanceTo(segment.End);
}
