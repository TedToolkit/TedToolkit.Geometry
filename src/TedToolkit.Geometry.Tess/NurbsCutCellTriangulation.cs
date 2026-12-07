namespace TedToolkit.Geometry.Tess;

// Adapts the UV ear clip and the facing optimization in nurbs-grid-mesh/src/trim.rs.
internal static class NurbsCutCellTriangulation
{
    private const int MaximumOptimizedRingSize = 40;

    internal static void Triangulate(int[] polygon, IReadOnlyList<NurbsTrimVertex> vertices, Vector3d normal,
        Action<int, int, int> add)
    {
        var ring = new List<int>(polygon.Length);
        for (var i = 0; i < polygon.Length; i++)
        {
            var current = polygon[i];
            var before = polygon[(i + polygon.Length - 1) % polygon.Length];
            if (current != before && vertices[current].Parameters != vertices[before].Parameters)
                ring.Add(current);
        }
        var ears = ClipEars(ring, vertices);
        if (ring.Count <= MaximumOptimizedRingSize && ears.Any(triangle => Facing(triangle, vertices, normal) <= .5) &&
            OptimizeFacing(ring, vertices, normal) is { } optimized)
            ears = optimized;
        foreach (var (a, b, c) in ears)
            add(a, b, c);
    }

    private static List<NurbsMeshTriangle> ClipEars(List<int> ring, IReadOnlyList<NurbsTrimVertex> vertices)
    {
        var open = new List<int>(ring);
        var triangles = new List<NurbsMeshTriangle>(Math.Max(0, ring.Count - 2));
        for (var guard = 0; open.Count > 3 && guard < 10_000; guard++)
        {
            var ear = -1;
            for (var i = 0; i < open.Count; i++)
            {
                var before = open[(i + open.Count - 1) % open.Count];
                var middle = open[i];
                var after = open[(i + 1) % open.Count];
                var a = vertices[before].Parameters;
                var b = vertices[middle].Parameters;
                var c = vertices[after].Parameters;
                if (Cross(a, b, c) <= 0 || open.Any(id => Blocks(a, b, c, vertices[id].Parameters)))
                    continue;
                triangles.Add(new(before, middle, after));
                ear = i;
                break;
            }
            if (ear < 0)
                break;
            open.RemoveAt(ear);
        }
        for (var i = 1; i < open.Count - 1; i++)
            triangles.Add(new(open[0], open[i], open[i + 1]));
        return triangles;

        static bool Blocks(Point2d a, Point2d b, Point2d c, Point2d p) =>
            p != a && p != b && p != c && Cross(a, b, p) >= 0 && Cross(b, c, p) >= 0 && Cross(c, a, p) >= 0;
    }

    private static List<NurbsMeshTriangle>? OptimizeFacing(List<int> ring, IReadOnlyList<NurbsTrimVertex> vertices,
        Vector3d normal)
    {
        if (ring.Count < 3 || normal == default)
            return null;
        var uv = ring.Select(id => vertices[id].Parameters).ToArray();
        var size = ring.Count;
        var chords = new bool[size, size];
        var best = new FacingChoice?[size, size];
        for (var i = 0; i < size - 1; i++)
        {
            best[i, i + 1] = new(double.PositiveInfinity, 0, 0);
            for (var j = i + 1; j < size; j++)
                chords[i, j] = j == i + 1 || i == 0 && j == size - 1 || IsDiagonal(uv, i, j);
        }

        // Dynamic programming maximizes the worst facing of each sub-polygon.
        for (var gap = 2; gap < size; gap++)
            for (var i = 0; i + gap < size; i++)
            {
                var j = i + gap;
                if (!chords[i, j])
                    continue;
                for (var k = i + 1; k < j; k++)
                {
                    if (best[i, k] is not { } left || best[k, j] is not { } right || Cross(uv[i], uv[k], uv[j]) <= 0)
                        continue;
                    var angle = Facing(new(ring[i], ring[k], ring[j]), vertices, normal);
                    var worst = Math.Min(Math.Min(left.Worst, right.Worst), angle);
                    var total = left.Total + right.Total + angle;
                    if (best[i, j] is not { } old || worst > old.Worst || worst == old.Worst && total > old.Total)
                        best[i, j] = new(worst, total, k);
                }
            }
        if (best[0, size - 1] is null)
            return null;

        var triangles = new List<NurbsMeshTriangle>(size - 2);
        var pending = new Stack<(int Start, int End)>();
        pending.Push((0, size - 1));
        while (pending.TryPop(out var cell))
        {
            var (i, j) = cell;
            if (j <= i + 1)
                continue;
            var k = best[i, j]!.Value.Apex;
            triangles.Add(new(ring[i], ring[k], ring[j]));
            pending.Push((i, k));
            pending.Push((k, j));
        }
        return triangles;
    }

    private static bool IsDiagonal(Point2d[] ring, int i, int j)
    {
        var count = ring.Length;
        var a = ring[i];
        var b = ring[j];
        if (!InCone(i, b) || !InCone(j, a))
            return false;
        for (var k = 0; k < count; k++)
        {
            var next = (k + 1) % count;
            var c = ring[k];
            var d = ring[next];
            if (k != i && k != j && OnSegment(c, a, b))
                return false;
            if (k == i || k == j || next == i || next == j)
                continue;
            if (Opposite(Cross(a, b, c), Cross(a, b, d)) && Opposite(Cross(c, d, a), Cross(c, d, b)) ||
                OnSegment(a, c, d) || OnSegment(b, c, d))
                return false;
        }
        return true;

        bool InCone(int k, Point2d other)
        {
            var before = ring[(k + count - 1) % count];
            var here = ring[k];
            var after = ring[(k + 1) % count];
            return Cross(before, here, after) >= 0
                ? Cross(here, other, before) > 0 && Cross(other, here, after) > 0
                : !(Cross(here, other, after) >= 0 && Cross(other, here, before) >= 0);
        }

        static bool Opposite(double a, double b) => a < 0 && b > 0 || a > 0 && b < 0;
        static bool OnSegment(Point2d p, Point2d a, Point2d b) => Cross(a, b, p) == 0 &&
            p.X >= Math.Min(a.X, b.X) && p.X <= Math.Max(a.X, b.X) &&
            p.Y >= Math.Min(a.Y, b.Y) && p.Y <= Math.Max(a.Y, b.Y);
    }

    private static double Facing(NurbsMeshTriangle triangle, IReadOnlyList<NurbsTrimVertex> vertices, Vector3d normal)
    {
        var a = vertices[triangle.A].Position;
        var ab = vertices[triangle.B].Position.OffsetFrom(a);
        var ac = vertices[triangle.C].Position.OffsetFrom(a);
        var cross = ab.Cross(ac);
        var scale = Math.Sqrt(cross.LengthSquared) * Math.Sqrt(normal.LengthSquared);
        if (scale > 0 && double.IsFinite(scale))
            return cross.Dot(normal) / scale;
        return ab.TryNormalizeDirection(out var u) && ac.TryNormalizeDirection(out var v) &&
            u.Cross(v).TryNormalizeDirection(out var triangleNormal) && normal.TryNormalizeDirection(out var faceNormal)
                ? triangleNormal.Dot(faceNormal) : 0;
    }

    private static double Cross(Point2d a, Point2d b, Point2d c) =>
        PlanarSegment.Cross(b.OffsetFrom(a), c.OffsetFrom(a));

    private readonly record struct FacingChoice(double Worst, double Total, int Apex);
}
