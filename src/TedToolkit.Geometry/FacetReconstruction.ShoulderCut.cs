// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded mesh clipping and shoulder selection in SolidCore's mesh_reconstruction/parts.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetShoulder(Vector3d Axis, double Level, double DoubledArea);

internal static partial class FacetReconstruction
{
    internal static Vector3d? AlignWithShoulders(Vector3d axis, ReadOnlySpan<Vector3d> shoulders, double size, double epsilon)
    {
        var bound = epsilon * 3;
        var direction = axis;
        foreach (var normal in shoulders)
        {
            var aligned = axis.Dot(normal) < 0 ? normal.Scale(-1) : normal;
            if (size * aligned.Subtract(axis).Length > bound)
                continue;
            direction = aligned;
            break;
        }
        Span<Vector3d> basis = stackalloc Vector3d[3];
        var count = 0;
        foreach (var normal in shoulders)
        {
            if (size * Math.Abs(axis.Dot(normal)) > bound)
                continue;
            var independent = normal;
            foreach (var prior in basis[..count])
                independent = independent.Subtract(prior.Scale(independent.Dot(prior)));
            if (size * independent.Length <= bound || independent.Length <= 1e-9 ||
                !independent.TryNormalizeDirection(out var unit))
                continue;
            direction = direction.Subtract(unit.Scale(direction.Dot(unit)));
            basis[count++] = unit;
            if (count == basis.Length)
                break;
        }
        return direction.Length > 1e-9 && direction.TryNormalizeDirection(out var resolved) &&
            size * resolved.Subtract(axis).Length <= bound ? resolved : null;
    }

    internal static FacetShoulder[] FindShoulders(FacetShellData mesh, FacetReconstructionAxis[] axes, double epsilon)
    {
        var totalArea = axes.Sum(axis => axis.DoubledArea);
        var cuts = new List<FacetShoulder>();
        var heights = new double[mesh.Points.Length];
        foreach (var candidate in axes.Take(6))
        {
            var axis = candidate.Direction;
            var lo = double.PositiveInfinity;
            var hi = double.NegativeInfinity;
            for (var i = 0; i < heights.Length; i++)
            {
                heights[i] = mesh.Points[i].OffsetFrom(default).Dot(axis);
                lo = Math.Min(lo, heights[i]);
                hi = Math.Max(hi, heights[i]);
            }
            var planes = new List<(double Height, double Area)>();
            foreach (var (a, b, c) in mesh.Triangles)
            {
                var (h0, h1, h2) = (heights[a], heights[b], heights[c]);
                if (Math.Max(h0, Math.Max(h1, h2)) - Math.Min(h0, Math.Min(h1, h2)) > epsilon)
                    continue;
                var height = (h0 + h1 + h2) / 3;
                if (height <= lo + 8 * epsilon || height >= hi - 8 * epsilon)
                    continue;
                var origin = mesh.Points[a];
                var area = mesh.Points[b].OffsetFrom(origin).Cross(mesh.Points[c].OffsetFrom(origin)).Length;
                planes.Add((height, area));
            }
            var first = cuts.Count;
            foreach (var (height, area) in planes.OrderBy(plane => plane.Height))
            {
                if (cuts.Count > first && Math.Abs(cuts[^1].Level - height) <= epsilon)
                    cuts[^1] = cuts[^1] with { DoubledArea = cuts[^1].DoubledArea + area };
                else
                    cuts.Add(new(axis, height, area));
            }
        }
        return [.. cuts.Where(cut => cut.DoubledArea >= totalArea * 1e-3).OrderByDescending(cut => cut.DoubledArea).Take(8)];
    }

    internal static FacetShellData? CutAtShoulder(FacetShellData mesh, FacetShoulder shoulder, bool positive,
        double epsilon, CancellationToken cancellationToken)
    {
        const double projectedDistanceLimit = 4;
        var axis = shoulder.Axis;
        var level = shoulder.Level;
        var sign = positive ? 1d : -1d;
        var output = new ShoulderCutMesh(epsilon);
        Span<(Point3d Position, double Distance)> corners = stackalloc (Point3d, double)[3];
        Span<Point3d> polygon = stackalloc Point3d[6];
        foreach (var (a, b, c) in mesh.Triangles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            corners[0] = Classify(mesh.Points[a]);
            corners[1] = Classify(mesh.Points[b]);
            corners[2] = Classify(mesh.Points[c]);
            if (corners[0].Distance == 0 && corners[1].Distance == 0 && corners[2].Distance == 0)
            {
                var (p, q, r) = (corners[0].Position, corners[1].Position, corners[2].Position);
                if (q.OffsetFrom(p).Cross(r.OffsetFrom(p)).Dot(axis) * sign < 0 && !output.AddTriangle(p, q, r))
                    return null;
                continue;
            }
            var count = 0;
            for (var i = 0; i < 3; i++)
            {
                var (first, da) = corners[i];
                var (last, db) = corners[(i + 1) % 3];
                if (da * sign >= 0)
                    Append(first, polygon, ref count, epsilon);
                if (da > 0 && db < 0 || da < 0 && db > 0)
                {
                    var crossing = first.Along(last.OffsetFrom(first), da / (da - db));
                    crossing = crossing.Along(axis, level - crossing.OffsetFrom(default).Dot(axis));
                    Append(crossing, polygon, ref count, epsilon);
                }
            }
            if (count > 2 && polygon[0].OffsetFrom(polygon[count - 1]).Length <= epsilon)
                count--;
            for (var i = 1; i + 1 < count; i++)
                if (!output.AddTriangle(polygon[0], polygon[i], polygon[i + 1]))
                    return null;
        }
        if (output.Triangles.Count == 0 || !output.ReadRim(axis, level, projectedDistanceLimit * epsilon, out var rim))
            return null;
        if (rim.Count > 0 && !CapShoulder(output.Points, output.Triangles, rim, axis, positive, epsilon, cancellationToken))
            return null;
        var triangles = output.Triangles.ToArray();
        return FacetReconstructionInput.IsClosed(triangles) ? new([.. output.Points], triangles) : null;

        (Point3d Position, double Distance) Classify(Point3d point)
        {
            var distance = point.OffsetFrom(default).Dot(axis) - level;
            return Math.Abs(distance) <= epsilon ? (point.Along(axis, -distance), 0) : (point, distance);
        }

        static void Append(Point3d point, Span<Point3d> polygon, ref int count, double epsilon)
        {
            if (count == 0 || point.OffsetFrom(polygon[count - 1]).Length > epsilon)
                polygon[count++] = point;
        }
    }

    private sealed class ShoulderCutMesh(double epsilon)
    {
        internal List<Point3d> Points { get; } = [];
        internal List<(uint A, uint B, uint C)> Triangles { get; } = [];
        private readonly Dictionary<(long X, long Y, long Z), List<uint>> _positions = [];

        internal bool AddTriangle(Point3d a, Point3d b, Point3d c)
        {
            if (b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length <= epsilon * epsilon)
                return true;
            var (u, v, w) = (PointAt(a), PointAt(b), PointAt(c));
            if (u != v && v != w && u != w)
                Triangles.Add((u, v, w));
            return Triangles.Count <= 50_000;
        }

        internal bool ReadRim(Vector3d axis, double level, double tolerance, out SortedDictionary<uint, uint> rim)
        {
            var uses = new Dictionary<(uint, uint), (uint Start, uint End, int Count)>();
            foreach (var (a, b, c) in Triangles)
            {
                Use(a, b);
                Use(b, c);
                Use(c, a);
            }
            rim = [];
            foreach (var (from, to, count) in uses.Values)
            {
                if (count == 2)
                    continue;
                if (count != 1 || !rim.TryAdd(to, from) ||
                    Math.Abs(Points[(int)from].OffsetFrom(default).Dot(axis) - level) > tolerance ||
                    Math.Abs(Points[(int)to].OffsetFrom(default).Dot(axis) - level) > tolerance)
                    return false;
            }
            return rim.Count <= MaximumSectionVertices;

            void Use(uint a, uint b)
            {
                var key = Undirected(a, b);
                uses[key] = (a, b, uses.GetValueOrDefault(key).Count + 1);
            }
        }

        private uint PointAt(Point3d point)
        {
            var key = ((long)Math.Floor(point.X / epsilon), (long)Math.Floor(point.Y / epsilon), (long)Math.Floor(point.Z / epsilon));
            for (var x = -1; x <= 1; x++)
            for (var y = -1; y <= 1; y++)
            for (var z = -1; z <= 1; z++)
            {
                if (!_positions.TryGetValue((key.Item1 + x, key.Item2 + y, key.Item3 + z), out var neighbors))
                    continue;
                foreach (var index in neighbors)
                    if (point.OffsetFrom(Points[(int)index]).Length <= epsilon)
                        return index;
            }
            var next = (uint)Points.Count;
            Points.Add(point);
            if (!_positions.TryGetValue(key, out var cell))
            {
                cell = [];
                _positions.Add(key, cell);
            }
            cell.Add(next);
            return next;
        }
    }
}
