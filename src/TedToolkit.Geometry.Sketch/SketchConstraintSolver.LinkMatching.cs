namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double LinkMatchTolerance = 1e-6;
    private const int MaximumLinkComparisons = 4_000_000;

    private readonly record struct ProjectedCurveMatch(int Replacement, bool Partial = false, bool Reversed = false);

    private static (int[] Points, ProjectedCurveMatch?[] Curves) MatchProjectedLink(SketchPoint2d[] oldPoints,
        SketchPoint2d[] freshPoints, int[] oldOwned, LinkCurve[] oldCurves, LinkCurve[] freshCurves,
        ReadOnlySpan<SketchLinkedCurveMatch2d> named, bool[] usedPoints, HashSet<SketchCurveRef2d> usedCurves,
        CancellationToken cancellationToken)
    {
        var pointMap = SketchConstraintAddressMap2d.InitializeMap(oldPoints.Length, 0);
        var curveMap = new ProjectedCurveMatch?[oldCurves.Length];
        var oldAddresses = oldCurves.Select((curve, index) => (curve.Address, index)).ToDictionary(item => item.Address, item => item.index);
        var newAddresses = freshCurves.Select((curve, index) => (curve.Address, index)).ToDictionary(item => item.Address, item => item.index);
        var claimed = new HashSet<int>();
        var namedPoints = new HashSet<(int Old, int Fresh)>();
        foreach (var name in named)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = oldAddresses[name.Previous];
            var b = newAddresses[name.Replacement];
            var old = oldCurves[a];
            var fresh = freshCurves[b];
            var forward = EndpointsAgree(old, fresh, false);
            var reverse = EndpointsAgree(old, fresh, true);
            if (old.Address.Kind != fresh.Address.Kind && forward == reverse)
                continue;

            var reversed = forward != reverse ? reverse : name.Reversed;
            claimed.Add(b);
            curveMap[a] = new(b, Reversed: reversed);
            if (old.Start >= 0 && fresh.Start >= 0)
            {
                namedPoints.Add((old.Start, reversed ? fresh.End : fresh.Start));
                namedPoints.Add((old.End, reversed ? fresh.Start : fresh.End));
            }
            if (old.Center >= 0 && fresh.Center >= 0)
                namedPoints.Add((old.Center, fresh.Center));
        }

        var taken = new bool[freshPoints.Length];
        var fromCounts = namedPoints.CountBy(pair => pair.Old).ToDictionary(entry => entry.Key, entry => entry.Value);
        var toCounts = namedPoints.CountBy(pair => pair.Fresh).ToDictionary(entry => entry.Key, entry => entry.Value);
        foreach (var (old, fresh) in namedPoints)
            if (fromCounts[old] == 1 && toCounts[fresh] == 1)
            {
                pointMap[old] = fresh;
                taken[fresh] = true;
            }

        var oldRoles = LinkRoles(oldCurves, oldPoints.Length);
        var freshRoles = LinkRoles(freshCurves, freshPoints.Length);
        var oldBounds = LinkBounds.Create(oldOwned.Select(index => oldPoints[index].Position));
        var freshBounds = LinkBounds.Create(freshPoints.Select(point => point.Position));
        var comparisons = MaximumLinkComparisons;
        ClaimPoints(usedOnly: true);
        ClaimPoints(usedOnly: false);
        MatchProjectedCircles(oldCurves, freshCurves, oldPoints, freshPoints, pointMap, curveMap, claimed, usedCurves,
            cancellationToken);
        VisitCurves(usedOnly: true);
        VisitCurves(usedOnly: false);
        ReleaseTrimmedEnds();
        return (pointMap, curveMap);

        bool EndpointsAgree(LinkCurve old, LinkCurve fresh, bool reversed) => old.Start >= 0 && fresh.Start >= 0 &&
            LinkNear(oldPoints[old.Start].Position, freshPoints[reversed ? fresh.End : fresh.Start].Position) &&
            LinkNear(oldPoints[old.End].Position, freshPoints[reversed ? fresh.Start : fresh.End].Position);

        void ClaimPoints(bool usedOnly)
        {
            var claims = new List<(int Old, int Fresh, bool Exact)>();
            foreach (var point in oldOwned)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (usedPoints[point] != usedOnly || pointMap[point] >= 0)
                    continue;
                if (comparisons < freshPoints.Length)
                    break;
                comparisons -= freshPoints.Length;
                var old = oldPoints[point].Position;
                var relative = oldBounds.Relative(old);
                var exact = -1;
                var disputed = false;
                var nearest = -1;
                var best = double.PositiveInfinity;
                var second = double.PositiveInfinity;
                for (var index = 0; index < freshPoints.Length; index++)
                {
                    if (taken[index] || oldRoles[point] != freshRoles[index])
                        continue;
                    var fresh = freshPoints[index].Position;
                    if (LinkNear(old, fresh))
                    {
                        disputed |= exact >= 0;
                        exact = index;
                    }
                    var distance = relative.DistanceTo(freshBounds.Relative(fresh));
                    if (distance < best)
                    {
                        (second, best) = (best, distance);
                        nearest = index;
                    }
                    else
                        second = Math.Min(second, distance);
                }
                if (exact >= 0 && !disputed)
                    claims.Add((point, exact, true));
                else if (exact < 0 && best < .1 && best < .5 * second)
                    claims.Add((point, nearest, false));
            }

            foreach (var claim in claims.GroupBy(item => item.Fresh))
            {
                var exact = claim.Where(item => item.Exact).ToArray();
                if (exact.Length == 1 || (exact.Length == 0 && claim.Count() == 1))
                {
                    var item = exact.Length == 1 ? exact[0] : claim.First();
                    pointMap[item.Old] = item.Fresh;
                    taken[item.Fresh] = true;
                }
            }
        }

        void VisitCurves(bool usedOnly)
        {
            var matches = new List<(int Old, ProjectedCurveMatch Match)>();
            for (var index = 0; index < oldCurves.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = oldCurves[index];
                if (curveMap[index].HasValue || usedCurves.Contains(curve.Address) != usedOnly ||
                    curve.Address.Kind == SketchCurveKind2d.Circle)
                    continue;
                if (comparisons < freshCurves.Length)
                    break;
                comparisons -= freshCurves.Length;
                if (FindCurve(curve) is { } match)
                    matches.Add((index, match));
            }
            foreach (var (old, match) in matches.OrderBy(item => item.Match.Partial))
            {
                // Multiple disappearing halves may still attach to the same circle.
                var toCircle = oldCurves[old].Address.Kind == SketchCurveKind2d.Arc &&
                    freshCurves[match.Replacement].Address.Kind == SketchCurveKind2d.Circle;
                if (claimed.Add(match.Replacement) || toCircle)
                    curveMap[old] = match;
            }
        }

        ProjectedCurveMatch? FindCurve(LinkCurve old)
        {
            ProjectedCurveMatch? whole = null;
            ProjectedCurveMatch? partial = null;
            var ambiguous = false;
            var ambiguousSupport = false;
            var bestLength = 0d;
            for (var index = 0; index < freshCurves.Length; index++)
            {
                var fresh = freshCurves[index];
                if (old.Address.Kind == SketchCurveKind2d.Arc && fresh.Address.Kind == SketchCurveKind2d.Circle &&
                    pointMap[old.Center] == fresh.Center &&
                    Math.Abs(old.Radius - fresh.Radius) <= LinkMatchTolerance * (1 + old.Radius))
                {
                    ambiguousSupport |= partial.HasValue;
                    partial = new(index, Partial: true);
                    continue;
                }
                if (claimed.Contains(index) || old.Address.Kind != fresh.Address.Kind)
                    continue;
                if (WholeMatch(old, fresh, out var reversed) && !IsShortenedSegment(old, fresh))
                {
                    ambiguous |= whole.HasValue;
                    whole = new(index, Reversed: reversed);
                }
                else if (old.Address.Kind == SketchCurveKind2d.Segment)
                {
                    var a = oldPoints[old.Start].Position;
                    var b = oldPoints[old.End].Position;
                    var u = freshPoints[fresh.Start].Position;
                    var v = freshPoints[fresh.End].Position;
                    var length = LinkOverlap(a, b, u, v);
                    var start = pointMap[old.Start];
                    var end = pointMap[old.End];
                    if (start >= 0 && end >= 0)
                    {
                        var over = LinkOverlap(freshPoints[start].Position, freshPoints[end].Position, u, v);
                        if (over > length)
                        {
                            length = over;
                            (a, b) = (freshPoints[start].Position, freshPoints[end].Position);
                        }
                    }
                    if (length > bestLength)
                    {
                        bestLength = length;
                        partial = new(index, true, b.OffsetFrom(a).Dot(v.OffsetFrom(u)) < 0);
                    }
                }
            }
            return ambiguous ? null : whole ?? (ambiguousSupport ? null : partial);
        }

        bool IsShortenedSegment(LinkCurve old, LinkCurve fresh)
        {
            if (old.Address.Kind != SketchCurveKind2d.Segment)
                return false;
            var a = oldPoints[old.Start].Position;
            var b = oldPoints[old.End].Position;
            var u = freshPoints[fresh.Start].Position;
            var v = freshPoints[fresh.End].Position;
            var length = u.DistanceTo(v);
            var tolerance = LinkMatchTolerance * (1 + Math.Max(a.OffsetFrom(default).Length, b.OffsetFrom(default).Length));
            return length < a.DistanceTo(b) - tolerance && LinkOverlap(a, b, u, v) >= length - tolerance && length > tolerance;
        }

        bool WholeMatch(LinkCurve old, LinkCurve fresh, out bool reversed)
        {
            reversed = old.Start >= 0 && fresh.End >= 0 && pointMap[old.Start] == fresh.End && pointMap[old.End] == fresh.Start;
            if (old.Points.Select(point => pointMap[point]).SequenceEqual(fresh.Points))
                return true;
            if (old.Address.Kind is SketchCurveKind2d.Segment or SketchCurveKind2d.Conic or SketchCurveKind2d.ControlSpline)
                return reversed && old.Points.Select(point => pointMap[point]).Reverse().SequenceEqual(fresh.Points);
            return old.Address.Kind == SketchCurveKind2d.Arc && pointMap[old.Points[1]] == fresh.Points[1] &&
                pointMap[old.Points[2]] == fresh.Points[2] &&
                (LinkNear(oldPoints[old.Center].Position, freshPoints[fresh.Center].Position) ||
                    (pointMap[old.Center] >= 0 && LinkNear(freshPoints[pointMap[old.Center]].Position, freshPoints[fresh.Center].Position)));
        }

        void ReleaseTrimmedEnds()
        {
            var wholePoints = new HashSet<int>();
            for (var index = 0; index < oldCurves.Length; index++)
                if (curveMap[index] is { Partial: false })
                    wholePoints.UnionWith(oldCurves[index].Points);
            for (var index = 0; index < oldCurves.Length; index++)
            {
                var old = oldCurves[index];
                if (old.Address.Kind != SketchCurveKind2d.Segment || curveMap[index] is not { Partial: true })
                    continue;
                foreach (var point in old.Points)
                    if (pointMap[point] is >= 0 && !wholePoints.Contains(point) &&
                        !LinkNear(oldPoints[point].Position, freshPoints[pointMap[point]].Position))
                        pointMap[point] = -1;
            }
        }
    }

    private static int[] LinkRoles(LinkCurve[] curves, int count)
    {
        var roles = new int[count];
        foreach (var curve in curves)
            foreach (var point in curve.Points)
            {
                var role = point == curve.Center ? 3 : point == curve.Start || point == curve.End ? 2 : 1;
                roles[point] = Math.Max(roles[point], role);
            }
        return roles;
    }

    private static bool LinkNear(Point2d a, Point2d b) => a.DistanceTo(b) <= LinkMatchTolerance *
        (1 + Math.Max(a.OffsetFrom(default).Length, b.OffsetFrom(default).Length));

    private static double LinkOverlap(Point2d a, Point2d b, Point2d u, Point2d v)
    {
        var edge = b.OffsetFrom(a);
        if (!edge.TryUnitize(out var axis))
            return 0;
        var first = u.OffsetFrom(a);
        var last = v.OffsetFrom(a);
        var tolerance = LinkMatchTolerance * (1 + Math.Max(a.OffsetFrom(default).Length, b.OffsetFrom(default).Length));
        if (Math.Abs(first.Cross(axis)) > tolerance || Math.Abs(last.Cross(axis)) > tolerance)
            return 0;
        var start = first.Dot(axis);
        var end = last.Dot(axis);
        var width = Math.Min(Math.Max(start, end), edge.Length) - Math.Max(Math.Min(start, end), 0);
        return width > tolerance ? width : 0;
    }

    private readonly record struct LinkBounds(double MinX, double MinY, double Width, double Height)
    {
        public static LinkBounds Create(IEnumerable<Point2d> points)
        {
            var minX = double.PositiveInfinity;
            var minY = double.PositiveInfinity;
            var maxX = double.NegativeInfinity;
            var maxY = double.NegativeInfinity;
            foreach (var point in points)
            {
                minX = Math.Min(minX, point.X);
                minY = Math.Min(minY, point.Y);
                maxX = Math.Max(maxX, point.X);
                maxY = Math.Max(maxY, point.Y);
            }
            return double.IsFinite(minX) ? new(minX, minY, maxX - minX, maxY - minY) : default;
        }

        public Point2d Relative(Point2d point) =>
            new(Width > LinkMatchTolerance ? (point.X - MinX) / Width : 0,
                Height > LinkMatchTolerance ? (point.Y - MinY) / Height : 0);
    }
}
