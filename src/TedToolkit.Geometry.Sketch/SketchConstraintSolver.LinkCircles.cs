namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double LinkConcentricTolerance = 1e-5;
    private const double LinkRadiusTolerance = 1e-7;

    private readonly record struct ProjectedCircle(int Index, Point2d Center, double Radius, bool Used);

    private static void MatchProjectedCircles(LinkCurve[] previous, LinkCurve[] current, SketchPoint2d[] oldPoints,
        SketchPoint2d[] newPoints, int[] matchedPoints, ProjectedCurveMatch?[] matches, HashSet<int> claimed,
        HashSet<SketchCurveRef2d> used, CancellationToken cancellationToken)
    {
        var old = new List<ProjectedCircle>();
        var fresh = new List<ProjectedCircle>();
        for (var index = 0; index < previous.Length; index++)
            if (previous[index] is { Address.Kind: SketchCurveKind2d.Circle } circle && !matches[index].HasValue)
                old.Add(new(index, oldPoints[circle.Center].Position, circle.Radius, used.Contains(circle.Address)));
        for (var index = 0; index < current.Length; index++)
            if (current[index] is { Address.Kind: SketchCurveKind2d.Circle } circle && !claimed.Contains(index))
                fresh.Add(new(index, newPoints[circle.Center].Position, circle.Radius, false));

        var remaining = MaximumLinkComparisons;
        var visited = new HashSet<int>();
        foreach (var seed in old.OrderByDescending(circle => circle.Used))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (visited.Contains(seed.Index))
                continue;
            if ((remaining -= old.Count + fresh.Count) < 0)
                break;
            var family = old.Where(circle => !visited.Contains(circle.Index) && Concentric(seed.Center, seed.Radius, circle)).ToArray();
            visited.UnionWith(family.Select(circle => circle.Index));
            var centerIndices = family.Select(circle => matchedPoints[previous[circle.Index].Center]).Where(index => index >= 0).ToHashSet();
            var center = matchedPoints[previous[seed.Index].Center];
            var targetCenter = center >= 0 ? newPoints[center].Position : seed.Center;
            var replacements = fresh.Where(circle => !claimed.Contains(circle.Index) &&
                (centerIndices.Contains(current[circle.Index].Center) || Concentric(targetCenter, seed.Radius, circle))).ToArray();
            foreach (var (before, after) in PairRadii(family, replacements, cancellationToken))
            {
                claimed.Add(after);
                matches[before] = new(after);
            }
        }

        static bool Concentric(Point2d center, double radius, ProjectedCircle circle) =>
            center.DistanceTo(circle.Center) <= LinkConcentricTolerance * (1 + Math.Min(radius, circle.Radius));
    }

    private static List<(int Old, int Current)> PairRadii(ProjectedCircle[] old, ProjectedCircle[] fresh,
        CancellationToken cancellationToken)
    {
        const int MaximumFamily = 512;
        var pairs = new List<(int, int)>();
        if (old.Length == 0 || fresh.Length == 0)
            return pairs;
        Array.Sort(old, (a, b) => a.Radius.CompareTo(b.Radius));
        Array.Sort(fresh, (a, b) => a.Radius.CompareTo(b.Radius));
        var blurredOld = FindBlurred(old);
        var blurredNew = FindBlurred(fresh);
        if (old.Length == fresh.Length && !blurredOld.Contains(true) && !blurredNew.Contains(true))
        {
            for (var index = 0; index < old.Length; index++)
                pairs.Add((old[index].Index, fresh[index].Index));
            return pairs;
        }
        if (Math.Max(old.Length, fresh.Length) > MaximumFamily)
            return pairs;

        var n = old.Length;
        var m = fresh.Length;
        var tolerance = LinkRadiusTolerance * (1 + Math.Max(old[^1].Radius, fresh[^1].Radius));
        var before = new RadiusPairCost[n + 1, m + 1];
        var after = new RadiusPairCost[n + 1, m + 1];
        for (var i = 1; i <= n; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var skipped = RadiusPairCost.Skip(old[i - 1]);
            before[i, 0] = before[i - 1, 0].Add(skipped);
            for (var j = 1; j <= m; j++)
                before[i, j] = RadiusPairCost.Least(before[i - 1, j].Add(skipped), before[i, j - 1],
                    before[i - 1, j - 1].Add(Match(i - 1, j - 1)));
        }
        for (var i = n - 1; i >= 0; i--)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var skipped = RadiusPairCost.Skip(old[i]);
            after[i, m] = after[i + 1, m].Add(skipped);
            for (var j = m - 1; j >= 0; j--)
                after[i, j] = RadiusPairCost.Least(after[i + 1, j].Add(skipped), after[i, j + 1],
                    after[i + 1, j + 1].Add(Match(i, j)));
        }

        var best = before[n, m];
        for (var i = 0; i < n; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var compatible = -1;
            var skipped = RadiusPairCost.Skip(old[i]);
            for (var j = 0; j <= m; j++)
            {
                if (before[i, j].Add(skipped).Add(after[i + 1, j]).Agrees(best, tolerance))
                {
                    compatible = -1;
                    break;
                }
                if (j == m || !before[i, j].Add(Match(i, j)).Add(after[i + 1, j + 1]).Agrees(best, tolerance))
                    continue;
                if (compatible >= 0)
                {
                    compatible = -1;
                    break;
                }
                compatible = j;
            }
            if (compatible >= 0)
                pairs.Add((old[i].Index, fresh[compatible].Index));
        }
        return pairs;

        RadiusPairCost Match(int i, int j) => blurredOld[i] || blurredNew[j]
            ? new(int.MaxValue, int.MaxValue, double.PositiveInfinity) : new(0, 0, Math.Abs(old[i].Radius - fresh[j].Radius));

        static bool[] FindBlurred(ProjectedCircle[] circles)
        {
            var blurred = new bool[circles.Length];
            for (var index = 1; index < circles.Length; index++)
                if (circles[index].Radius - circles[index - 1].Radius <= LinkRadiusTolerance * (1 + circles[index].Radius))
                    blurred[index] = blurred[index - 1] = true;
            return blurred;
        }
    }

    private readonly record struct RadiusPairCost(int LostUsed, int Lost, double Movement)
    {
        public static RadiusPairCost Skip(ProjectedCircle circle) => new(circle.Used ? 1 : 0, 1, 0);
        public RadiusPairCost Add(RadiusPairCost other) => double.IsPositiveInfinity(Movement) ? this :
            double.IsPositiveInfinity(other.Movement) ? other : new(LostUsed + other.LostUsed, Lost + other.Lost, Movement + other.Movement);
        public bool Agrees(RadiusPairCost other, double tolerance) => LostUsed == other.LostUsed && Lost == other.Lost &&
            Math.Abs(Movement - other.Movement) <= tolerance;

        public static RadiusPairCost Least(RadiusPairCost a, RadiusPairCost b, RadiusPairCost c) => Least(Least(a, b), c);

        private static RadiusPairCost Least(RadiusPairCost a, RadiusPairCost b) =>
            a.LostUsed != b.LostUsed ? (a.LostUsed < b.LostUsed ? a : b) :
            a.Lost != b.Lost ? (a.Lost < b.Lost ? a : b) : (a.Movement <= b.Movement ? a : b);
    }
}
