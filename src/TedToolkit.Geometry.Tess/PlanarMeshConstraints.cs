using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

internal sealed class PlanarMeshConstraints(int limit, string argument)
{
    private readonly Dictionary<Point2d, int> _sites = [];
    private readonly HashSet<Side> _boundaries = [];
    internal List<Point2d> Points { get; } = [];

    internal int AddSite(Point2d point)
    {
        if (_sites.TryGetValue(point, out var index))
            return index;
        if (Points.Count == limit)
            throw new ArgumentException($"Planar triangulation exceeds the {limit} distinct vertex limit.", argument);
        index = Points.Count;
        _sites.Add(point, index);
        Points.Add(point);
        return index;
    }

    internal void AddBoundary(int[] loop)
    {
        for (var i = 0; i < loop.Length; i++)
            _boundaries.Add(Side.Of(loop[i], loop[(i + 1) % loop.Length]));
    }

    internal Side[] SplitBoundaries()
    {
        var bounds = _boundaries.Select(side => new Span(side, Points[side.A], Points[side.B]))
            .OrderBy(span => span.Min.X).ThenBy(span => span.Min.Y).ToArray();
        var cuts = new HashSet<int>?[bounds.Length];
        var predicates = new PlanarPredicates(Points);
        for (var i = 0; i < bounds.Length; i++)
        {
            var first = bounds[i];
            for (var j = i + 1; j < bounds.Length && bounds[j].Min.X <= first.Max.X; j++)
            {
                var second = bounds[j];
                if (first.Min.Y > second.Max.Y || second.Min.Y > first.Max.Y)
                    continue;
                var a = first.Side;
                var b = second.Side;
                var firstA = predicates.Orientation(a.A, a.B, b.A);
                var firstB = predicates.Orientation(a.A, a.B, b.B);
                var secondA = predicates.Orientation(b.A, b.B, a.A);
                var secondB = predicates.Orientation(b.A, b.B, a.B);
                if (firstA * firstB < 0 && secondA * secondB < 0)
                {
                    var crossing = AddSite(predicates.Intersection(a.A, a.B, b.A, b.B));
                    AddCut(i, crossing);
                    AddCut(j, crossing);
                    continue;
                }
                if (firstA == 0 && first.Contains(Points[b.A]))
                    AddCut(i, b.A);
                if (firstB == 0 && first.Contains(Points[b.B]))
                    AddCut(i, b.B);
                if (secondA == 0 && second.Contains(Points[a.A]))
                    AddCut(j, a.A);
                if (secondB == 0 && second.Contains(Points[a.B]))
                    AddCut(j, a.B);
            }
        }

        var result = new HashSet<Side>();
        for (var i = 0; i < bounds.Length; i++)
        {
            var side = bounds[i].Side;
            if (side.A == side.B)
                continue;
            if (cuts[i] is not { } split)
            {
                result.Add(side);
                continue;
            }

            split.Add(side.A);
            split.Add(side.B);
            var span = Points[side.B].OffsetFrom(Points[side.A]);
            var ordered = Math.Abs(span.X) >= Math.Abs(span.Y)
                ? split.OrderBy(k => Points[k].X).ThenBy(k => span.X * span.Y < 0 ? -Points[k].Y : Points[k].Y)
                : split.OrderBy(k => Points[k].Y).ThenBy(k => span.X * span.Y < 0 ? -Points[k].X : Points[k].X);
            var before = -1;
            foreach (var vertex in ordered)
            {
                if (before >= 0)
                    result.Add(Side.Of(before, vertex));
                before = vertex;
            }
        }
        return [.. result];

        void AddCut(int span, int vertex)
        {
            var side = bounds[span].Side;
            if (vertex != side.A && vertex != side.B)
                (cuts[span] ??= []).Add(vertex);
        }
    }

    private readonly record struct Span(Side Side, Point2d A, Point2d B)
    {
        internal Point2d Min { get; } = new(Math.Min(A.X, B.X), Math.Min(A.Y, B.Y));
        internal Point2d Max { get; } = new(Math.Max(A.X, B.X), Math.Max(A.Y, B.Y));

        internal bool Contains(Point2d point) =>
            point.X >= Min.X && point.X <= Max.X && point.Y >= Min.Y && point.Y <= Max.Y;
    }
}
