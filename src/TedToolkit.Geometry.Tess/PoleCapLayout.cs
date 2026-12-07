// Adapts pole_caps, cap_ring, and cap_fan in SolidCore's solidcore-tess/src/mesher/mod.rs. See NOTICE.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

internal sealed record PoleCapLayout(int[][] Loops, List<ChartTriangle> Fans, Dictionary<Side, PoleCapLayout.PoleRingSide> RingSides)
{
    private const double RingMargin = .02;
    private const double RingRoom = .9;
    private const int RingProbes = 256;
    private const int MaximumRingRefinements = 16;
    private const int MaxRingSplits = 2;

    internal static PoleCapLayout? TryCreate(BSplineSurface surface, List<Point2d> parameters, Point3d[] held,
        int[][] loops, double angle, double chord, double sideLength, int pointBudget, Action<Side, double>? requestSplit,
        IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, Func<Point3d, double>? lengthAt = null,
        PeriodicFaceChart periodic = default, SurfaceChartPoles? poleChart = null)
    {
        var collapsed = (poleChart ?? new(surface, periodic, allowRoundoff: true)).BindReach(chord, poleCandidates);
        var atPole = parameters.Select(uv => collapsed(uv, SurfaceParameterAxis.U) || collapsed(uv, SurfaceParameterAxis.V)).ToArray();
        if (!atPole.Contains(true))
            return null;

        var cappedLoops = new int[loops.Length][];
        var points = new List<Point2d>(parameters);
        var occupied = points.ToHashSet();
        var fans = new List<ChartTriangle>();
        var ringSides = new Dictionary<Side, PoleRingSide>();
        var predicates = new PlanarPredicates(points);
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = loops[i];
            var first = Array.FindIndex(loop, index => !atPole[index]);
            if (first < 0)
                return null;
            var capped = new List<int>(loop.Length);
            for (var offset = 0; offset < loop.Length; offset++)
            {
                var vertex = At(offset);
                if (!atPole[vertex])
                {
                    capped.Add(vertex);
                    continue;
                }
                var before = At(offset - 1);
                var copies = new List<int>();
                while (offset < loop.Length && atPole[At(offset)])
                    copies.Add(At(offset++));
                var after = At(offset);
                offset--;
                if (before == after || parameters[before] == parameters[after])
                    return null;

                if (!RingFits(before, after, copies, parameters, loops))
                {
                    Split(before, copies[0], .5);
                    Split(copies[^1], after, .5);
                    return null;
                }
                var room = pointBudget - (points.Count - held.Length);
                var localSide = SurfaceMeshSizing.Local(sideLength, lengthAt, held[copies[0]]);
                if (!TryBuildRing(surface, periodic, held, parameters, before, after, copies, angle, chord, localSide, room,
                        out var interior, out var ringReach))
                    return null;
                if (interior.Any(p => !occupied.Add(p)))
                {
                    Split(before, copies[0], .5);
                    Split(copies[^1], after, .5);
                    return null;
                }
                var firstDistance = held[before].OffsetFrom(held[copies[0]]).Length;
                var lastDistance = held[after].OffsetFrom(held[copies[^1]]).Length;
                if (firstDistance > ringReach)
                    Split(before, copies[0], 1 - RingRoom * (ringReach / firstDistance));
                if (lastDistance > ringReach)
                    Split(copies[^1], after, RingRoom * (ringReach / lastDistance));

                var start = points.Count;
                points.AddRange(interior);
                var indices = Enumerable.Range(start, interior.Length).ToArray();
                int[] ring = [before, .. indices, after];
                var fan = BuildFan(copies, ring, held, predicates);
                if (fan is null)
                    return null;
                for (var k = 1; k < ring.Length; k++)
                    if (!ringSides.TryAdd(Side.Of(ring[k - 1], ring[k]), new(-1, 0)))
                    {
                        Split(before, copies[0], .5);
                        Split(copies[^1], after, .5);
                        return null;
                    }
                foreach (var triangle in fan)
                {
                    for (var j = 0; j < 3; j++)
                    {
                        var side = triangle.GetSide(j);
                        if (ringSides.TryGetValue(side, out var link) && link.FanIndex == -1)
                            ringSides[side] = new(fans.Count, 0);
                    }
                    fans.Add(triangle);
                }
                capped.AddRange(indices);
            }
            if (capped.Count < 3)
                return null;
            cappedLoops[i] = [.. capped];

            int At(int step) => loop[(first + step) % loop.Length];
        }

        parameters.AddRange(points.Skip(parameters.Count));
        return new(cappedLoops, fans, ringSides);

        void Split(int from, int to, double fraction) =>
            requestSplit?.Invoke(Side.Of(from, to), from < to ? fraction : 1 - fraction);
    }

    internal Insertion? TryHalve(PlanarTriangulation mesh, List<Point2d> sites, List<Point3d> positions,
        Side side, int inside, Func<Point2d, Point3d> evaluate, double minimumAngle, double clearance)
    {
        if (!RingSides.TryGetValue(side, out var link) || link.FanIndex < 0 || link.Depth >= MaxRingSplits)
            return null;
        var fan = Fans[link.FanIndex];
        var apex = fan.Opposite(side);
        var pole = positions[apex];
        var a = positions[side.A];
        var b = positions[side.B];
        if (.5 * TriangleShapeGeometry.Angle(pole, a, b) + 1e-12 < minimumAngle)
            return null;

        var uvA = sites[side.A];
        var uvB = sites[side.B];
        var middle = new Point2d(double.Lerp(uvA.X, uvB.X, .5), double.Lerp(uvA.Y, uvB.Y, .5));
        var point = evaluate(middle);
        var opposite = positions[mesh.GetTriangle(inside).Opposite(side)];
        if (point.OffsetFrom(a).Length < clearance || point.OffsetFrom(b).Length < clearance ||
            point.OffsetFrom(pole).Length < clearance || point.OffsetFrom(opposite).Length < clearance ||
            TriangleShapeGeometry.Angle(pole, a, point) + 1e-12 < minimumAngle ||
            TriangleShapeGeometry.Angle(pole, point, b) + 1e-12 < minimumAngle)
            return null;

        var vertex = sites.Count;
        if (mesh.SplitCapRing(middle, side, inside, apex) is not { } insertion)
            return null;
        positions.Add(point);
        for (var i = 0; i < 3; i++)
        {
            if (fan.GetSide(i) != side)
                continue;
            var from = fan.GetVertex(i);
            var to = fan.GetVertex((i + 1) % 3);
            RingSides.Remove(side);
            RingSides.Add(Side.Of(from, vertex), new(link.FanIndex, link.Depth + 1));
            RingSides.Add(Side.Of(to, vertex), new(Fans.Count, link.Depth + 1));
            Fans[link.FanIndex] = new(from, vertex, apex);
            Fans.Add(new(vertex, to, apex));
            break;
        }
        return insertion;
    }

    private static bool TryBuildRing(BSplineSurface surface, PeriodicFaceChart periodic, Point3d[] held, List<Point2d> uv, int before, int after,
        List<int> copies, double angle, double chord, double sideLength, int room, out Point2d[] interior, out double reach)
    {
        interior = [];
        reach = double.PositiveInfinity;
        var maxSegments = Math.Min(AdaptiveEdgeSampling.MaxSamples, (long)room + 1);
        var groups = 1;
        for (var i = 1; i < copies.Count; i++)
            if (held[copies[i - 1]] != held[copies[i]])
                groups++;
        var minimumSegments = groups > 1 ? 2 : 1;
        if (maxSegments < minimumSegments)
            return false;

        var pole = held[copies[0]];
        var table = new (Point3d Position, double Turn)[RingProbes + 1];
        table[0] = (At(0), 0);
        for (var i = 1; i <= RingProbes; i++)
        {
            var point = At(i / (double)RingProbes);
            var last = table[i - 1];
            table[i] = (point, last.Turn + TriangleShapeGeometry.Angle(pole, last.Position, point));
        }
        var turn = table[^1].Turn;
        var least = Math.Max(minimumSegments, Segments(turn, Math.PI / 2));
        if (least > maxSegments)
            return false;
        var segments = (int)Math.Clamp(Segments(turn, angle), least, maxSegments);
        var rise = Math.Sin(turn / (4 * segments));
        reach = Math.Min(sideLength, (chord / 2) / (rise * rise));

        var ring = Divide(segments);
        while (segments > least && HasSharpPoleAngle(ring))
            ring = Divide(--segments);
        var sag = MaximumSag(ring);
        if (sag > chord)
        {
            // A cone's ring turns more in its own plane than its rays do about the apex.
            // Use the sampled sag to request a nearer ring before adding shorter chords.
            var distance = Math.Max(held[before].OffsetFrom(held[copies[0]]).Length,
                held[after].OffsetFrom(held[copies[^1]]).Length);
            reach = Math.Min(reach, distance * (chord / sag));
        }
        for (var round = 0; round < MaximumRingRefinements && segments < maxSegments && sag > chord; round++)
        {
            segments = (int)Math.Min(maxSegments, segments + (segments + 3) / 4);
            ring = Divide(segments);
            sag = MaximumSag(ring);
        }
        interior = ring.Skip(1).Take(ring.Length - 2).Select(node => ParameterAt(node.Fraction)).ToArray();
        return true;

        Point2d ParameterAt(double fraction) => new(double.Lerp(uv[before].X, uv[after].X, fraction),
            double.Lerp(uv[before].Y, uv[after].Y, fraction));

        Point3d At(double fraction)
        {
            var bounds = surface.ActiveSurfaceBounds;
            var p = periodic.Wrap(ParameterAt(fraction), bounds);
            return surface.Evaluate(bounds.U.Clamp(p.X), bounds.V.Clamp(p.Y));
        }

        (double Fraction, Point3d Position)[] Divide(int count)
        {
            var nodes = new (double Fraction, Point3d Position)[count + 1];
            nodes[0] = (0, held[before]);
            nodes[^1] = (1, held[after]);
            var sample = 1;
            for (var i = 1; i < count; i++)
            {
                var goal = turn * (i / (double)count);
                while (table[sample].Turn < goal && sample < RingProbes)
                    sample++;
                var lower = table[sample - 1];
                var lo = (sample - 1d) / RingProbes;
                var hi = sample / (double)RingProbes;
                for (var round = 0; round < 48; round++)
                {
                    var middle = double.Lerp(lo, hi, .5);
                    if (lower.Turn + TriangleShapeGeometry.Angle(pole, lower.Position, At(middle)) < goal)
                        lo = middle;
                    else
                        hi = middle;
                }
                var t = double.Lerp(lo, hi, .5);
                nodes[i] = (t, At(t));
            }
            return nodes;
        }

        bool HasSharpPoleAngle((double Fraction, Point3d Position)[] ring)
        {
            for (var i = 1; i < ring.Length; i++)
                if (TriangleShapeGeometry.Angle(pole, ring[i - 1].Position, ring[i].Position) + 1e-12 < angle)
                    return true;
            return false;
        }

        double MaximumSag((double Fraction, Point3d Position)[] ring)
        {
            var maximum = 0d;
            for (var i = 1; i < ring.Length; i++)
            {
                var a = ring[i - 1];
                var b = ring[i];
                var segment = b.Position.OffsetFrom(a.Position);
                var length = segment.Length;
                var direction = length > 0 ? segment.Divide(length) : default;
                for (var quarter = 1; quarter < 4; quarter++)
                {
                    var point = At(double.Lerp(a.Fraction, b.Fraction, quarter / 4d));
                    var along = Math.Clamp(point.OffsetFrom(a.Position).Dot(direction), 0, length);
                    maximum = Math.Max(maximum, point.OffsetFrom(a.Position.Along(direction, along)).Length);
                }
            }
            return maximum;
        }
    }

    private static int Segments(double turn, double target) =>
        (int)Math.Clamp(Math.Max(Math.Floor(turn / (target * (1 + RingMargin))), Math.Ceiling(turn / (Math.PI / 2))),
            1, AdaptiveEdgeSampling.MaxSamples);

    internal static ChartTriangle[]? BuildFan(IReadOnlyList<int> copies, int[] ring, Point3d[] held, PlanarPredicates predicates)
    {
        var groups = new List<(int First, int Past)>();
        var start = 0;
        for (var i = 1; i < copies.Count; i++)
            if (held[copies[i - 1]] != held[copies[i]])
            {
                groups.Add((start, i));
                start = i;
            }
        groups.Add((start, copies.Count));
        var lastRing = ring.Length - 2;
        if (groups.Count > 1 && lastRing == 0)
            return null;

        var sign = predicates.Orientation(ring[0], ring[^1], copies[0]);
        if (sign == 0)
            return null;
        var result = new List<ChartTriangle>();
        var from = 0;
        for (var g = 0; g < groups.Count; g++)
        {
            var (first, past) = groups[g];
            var to = g + 1 == groups.Count ? lastRing : Math.Max(1, (int)((long)(g + 1) * lastRing / groups.Count));
            for (var k = from; k < to; k++)
                if (!Add(copies[first], ring[k], ring[k + 1]))
                    return null;
            for (var k = first + 1; k < past; k++)
                if (!Add(copies[k], copies[k - 1], ring[to]))
                    return null;
            if (past < copies.Count && !Add(copies[past], copies[past - 1], ring[to]))
                return null;
            from = to;
        }
        return Add(copies[^1], ring[^2], ring[^1]) ? [.. result] : null;

        bool Add(int a, int b, int c)
        {
            var winding = predicates.Orientation(a, b, c);
            if (winding != sign)
                return false;
            result.Add(winding > 0 ? new(a, b, c) : new(a, c, b));
            return true;
        }
    }

    private static bool RingFits(int before, int after, List<int> copies, List<Point2d> points, int[][] loops)
    {
        var a = points[before];
        var b = points[after];
        var dx = b.X - a.X;
        var dy = b.Y - a.Y;
        var span = dx * dx + dy * dy;
        if (!(span > 0 && double.IsFinite(span)))
            return false;
        var run = copies.Select(i => Across(points[i])).ToArray();
        if (run.Any(side => !double.IsFinite(side)))
            return false;
        var farthest = run.MaxBy(side => Math.Abs(side));
        if (farthest == 0 || run.Any(side => Math.Sign(side) == -Math.Sign(farthest)))
            return false;
        var own = copies.ToHashSet();
        own.Add(before);
        own.Add(after);
        foreach (var loop in loops)
            for (var k = 0; k < loop.Length; k++)
            {
                var start = loop[k];
                var end = loop[(k + 1) % loop.Length];
                if (own.Contains(start))
                    continue;
                var p = points[start];
                var x = Across(p);
                if (Inside(Along(p)) && (x == 0 || Math.Sign(x) == Math.Sign(farthest)))
                    return false;
                if (own.Contains(end))
                    continue;
                var q = points[end];
                var y = Across(q);
                if (x * y < 0 && Inside(double.Lerp(Along(p), Along(q), x / (x - y))))
                    return false;
            }
        return true;

        double Across(Point2d p) => dx * (p.Y - a.Y) - dy * (p.X - a.X);
        double Along(Point2d p) => dx * (p.X - a.X) + dy * (p.Y - a.Y);
        bool Inside(double x) => x > 0 && x < span;
    }

    internal readonly record struct PoleRingSide(int FanIndex, int Depth);
}
