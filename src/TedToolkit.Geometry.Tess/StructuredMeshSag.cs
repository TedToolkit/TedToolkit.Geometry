// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/sag.rs.

using Side = TedToolkit.Geometry.Tess.PlanarTriangulation.Side;
using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

internal sealed class StructuredMeshSag(Func<Point2d, StructuredMeshSag.Sample?> evaluate,
    Func<Point2d, SurfaceParameterAxis, bool> isCollapsed)
{
    private const double Degree = Math.PI / 180;
    private const double MinimumFlipAngle = 1e-3;
    private readonly Dictionary<Point2d, (bool U, bool V)> _poles = [];

    internal Result? Apply(Point2d[] boundary, Point3d[] held, FaceChartGrid grid, double tolerance, int budget,
        bool flip = true)
    {
        var chart = new List<Point2d>(boundary.Length + grid.Interior.Length);
        chart.AddRange(boundary);
        chart.AddRange(grid.Interior);
        var positions = new List<Point3d>(chart.Count);
        positions.AddRange(held);
        foreach (var uv in grid.Interior)
        {
            if (evaluate(uv) is not { } point)
                return null;
            positions.Add(point.Position);
        }
        var intrinsic = new Point3d[boundary.Length];
        var displaced = new bool[intrinsic.Length];
        for (var i = 0; i < intrinsic.Length; i++)
        {
            intrinsic[i] = evaluate(boundary[i])?.Position ?? held[i];
            displaced[i] = intrinsic[i] != held[i];
        }

        var triangles = grid.Triangles.ToList();
        var sides = Incidence(triangles);
        var pending = new Stack<int>(Enumerable.Range(0, triangles.Count).Reverse());
        var sag = new Dictionary<Side, double>();
        var blocked = new HashSet<Side>();
        var shortest = tolerance * 1e-3;
        var limit = chart.Count + budget;
        var capped = false;
        while (pending.TryPop(out var index))
        {
            if (chart.Count == limit)
            {
                capped = true;
                break;
            }
            var triangle = triangles[index];
            var worst = 0d;
            var split = default(Side);
            for (var i = 0; i < 3; i++)
            {
                var side = triangle.GetSide(i);
                if (!CanSplit(side))
                    continue;
                if (!sag.TryGetValue(side, out var gap))
                {
                    gap = Gap(Mean(chart[side.A], chart[side.B]), Corner(side.A).Midpoint(Corner(side.B))) ?? 0;
                    sag.Add(side, gap);
                }
                if (gap >= worst)
                    (worst, split) = (gap, side);
            }
            if (worst <= tolerance &&
                (worst <= .25 * tolerance || Gap(Mean(chart[triangle.A], chart[triangle.B], chart[triangle.C]),
                    Average(Corner(triangle.A), Corner(triangle.B), Corner(triangle.C))) is not double deviation || deviation <= tolerance))
                continue;

            var from = index;
            split = FlatLongest(triangle, 150 * Degree) ?? split;
            // The neighbor's longer side is split first when splitting this side would flatten that triangle.
            while (sides.TryGetValue(split, out var neighbors) && neighbors.Count == 2)
            {
                var next = neighbors[0] == from ? neighbors[1] : neighbors[0];
                if (FlatLongest(triangles[next], 90 * Degree) is not { } longest || longest == split)
                    break;
                (split, from) = (longest, next);
            }

            var uv = Mean(chart[split.A], chart[split.B]);
            if (uv == chart[split.A] || uv == chart[split.B] || evaluate(uv) is not { } middle)
            {
                blocked.Add(split);
                pending.Push(index);
                continue;
            }
            if (from != index)
                pending.Push(index);
            var inserted = chart.Count;
            chart.Add(uv);
            positions.Add(middle.Position);
            sag.Remove(split);
            var incidence = sides[split];
            sides.Remove(split);
            foreach (var old in incidence)
            {
                var (a, b, c) = RotateTo(triangles[old], split);
                var added = triangles.Count;
                triangles[old] = new(a, inserted, c);
                triangles.Add(new(inserted, b, c));
                Retag(sides, Side.Of(b, c), old, added);
                AddSide(sides, Side.Of(a, inserted), old);
                AddSide(sides, Side.Of(inserted, b), added);
                AddSide(sides, Side.Of(inserted, c), old);
                AddSide(sides, Side.Of(inserted, c), added);
                pending.Push(old);
                pending.Push(added);
            }
        }

        if (flip)
            Flip(chart, positions, triangles, sides, tolerance);
        var boundaryResidual = false;
        if (Array.IndexOf(displaced, true) >= 0)
            foreach (var triangle in triangles)
            {
                if (!Displaced(triangle.A) && !Displaced(triangle.B) && !Displaced(triangle.C))
                    continue;
                if (!MeasureTriangle(chart, positions, triangle, tolerance).Within)
                {
                    boundaryResidual = true;
                    break;
                }
            }

        var result = new FaceChartGrid(chart.Skip(boundary.Length).ToArray(), [.. triangles]);
        return new(result, capped, blocked.Count > 0, boundaryResidual);

        bool Displaced(int i) => i < displaced.Length && displaced[i];
        Point3d Corner(int i) => i < intrinsic.Length ? intrinsic[i] : positions[i];
        bool CanSplit(Side s) => !blocked.Contains(s) && sides.TryGetValue(s, out var on) && on.Count == 2 &&
            Length(s) > shortest;
        double Length(Side s) => positions[s.A].OffsetFrom(positions[s.B]).Length;

        Side? FlatLongest(Triangle t, double angle)
        {
            var axis = 0;
            Span<double> lengths = stackalloc double[3];
            for (var i = 0; i < lengths.Length; i++)
            {
                lengths[i] = Length(t.GetSide(i));
                if (lengths[i] >= lengths[axis])
                    axis = i;
            }
            var edge = t.GetSide(axis);
            var l = lengths[axis];
            var a = lengths[(axis + 1) % 3];
            var b = lengths[(axis + 2) % 3];
            return a > 0 && b > 0 && (a * a + b * b - l * l) / (2 * a * b) < Math.Cos(angle) && CanSplit(edge)
                ? edge : null;
        }
    }

    internal (double Maximum, int Unmeasured) Measure(Point2d[] boundary, Point3d[] held, FaceChartGrid grid)
    {
        Point2d[] chart = [.. boundary, .. grid.Interior];
        Point3d?[] positions = [.. held.Select(p => (Point3d?)p), .. grid.Interior.Select(q => evaluate(q)?.Position)];
        var maximum = 0d;
        var unmeasured = 0;
        foreach (var t in grid.Triangles)
        {
            var measured = MeasureTriangle(chart, positions, t, double.PositiveInfinity);
            maximum = Math.Max(maximum, measured.Maximum);
            unmeasured += measured.Unmeasured;
        }
        return (maximum, unmeasured);
    }

    internal BrepFaceRefinementLimit? MeasureLimit(int face, Point2d[] boundary, Point3d[] held, Result refined,
        double tolerance, BrepFaceGridThinning? thinning)
    {
        var reason = FaceRefinementLimitReason.None;
        if (thinning.HasValue)
            reason |= FaceRefinementLimitReason.GridThinned;
        if (refined.Capped)
            reason |= FaceRefinementLimitReason.PointBudget;
        if (refined.Blocked)
            reason |= FaceRefinementLimitReason.ParameterResolution;
        if (refined.BoundaryResidual)
            reason |= FaceRefinementLimitReason.FixedBoundary;
        if (reason == FaceRefinementLimitReason.None)
            return null;

        var (maximum, unmeasured) = Measure(boundary, held, refined.Grid);
        if (unmeasured > 0)
            reason |= FaceRefinementLimitReason.ParameterResolution;
        return new(face, reason, maximum, maximum / tolerance)
        {
            ChordTolerance = tolerance,
            UnmeasuredSampleCount = unmeasured,
            GridThinning = thinning,
        };
    }

    private (double Maximum, int Unmeasured, bool Within) MeasureTriangle(IReadOnlyList<Point2d> chart,
        IReadOnlyList<Point3d> positions, Triangle triangle, double tolerance) =>
        MeasureTriangle(chart, triangle, positions[triangle.A], positions[triangle.B], positions[triangle.C], tolerance);

    private (double Maximum, int Unmeasured, bool Within) MeasureTriangle(IReadOnlyList<Point2d> chart,
        IReadOnlyList<Point3d?> positions, Triangle triangle, double tolerance) =>
        MeasureTriangle(chart, triangle, positions[triangle.A], positions[triangle.B], positions[triangle.C], tolerance);

    private (double Maximum, int Unmeasured, bool Within) MeasureTriangle(IReadOnlyList<Point2d> chart,
        Triangle t, Point3d? pa, Point3d? pb, Point3d? pc, double tolerance)
    {
        if (pa is not { } a || pb is not { } b || pc is not { } c)
            return (0, 4, false);
        var (u, v, w) = (chart[t.A], chart[t.B], chart[t.C]);
        var maximum = 0d;
        var missing = 0;
        Check(Mean(u, v, w), Average(a, b, c));
        Check(Mean(u, v), a.Midpoint(b));
        Check(Mean(v, w), b.Midpoint(c));
        Check(Mean(w, u), c.Midpoint(a));
        return (maximum, missing, missing == 0 && maximum <= tolerance);

        void Check(Point2d uv, Point3d chord)
        {
            if (Gap(uv, chord) is { } gap)
                maximum = Math.Max(maximum, gap);
            else
                missing++;
        }
    }

    private void Flip(List<Point2d> chart, List<Point3d> positions, List<Triangle> triangles,
        Dictionary<Side, List<int>> sides, double tolerance)
    {
        var pending = new Stack<Side>(sides.Where(pair => pair.Value.Count == 2).Select(pair => pair.Key)
            .OrderBy(side => side.A).ThenBy(side => side.B));
        var cached = new double?[triangles.Count];
        var budget = (long)triangles.Count * 8;
        while (pending.TryPop(out var e) && budget > 0)
        {
            if (!sides.TryGetValue(e, out var on) || on.Count != 2)
                continue;
            var (i, j) = (on[0], on[1]);
            var (first, second) = (triangles[i], triangles[j]);
            var (a, b, c) = RotateTo(first, e);
            var d = second.Opposite(e);
            var diagonal = Side.Of(c, d);
            if (c == d || sides.ContainsKey(diagonal))
                continue;
            var left = new Triangle(a, d, c);
            var right = new Triangle(d, b, c);
            var signedArea = Area(first);
            var sign = signedArea > 0 ? 1 : signedArea < 0 ? -1 : 0;
            if (sign == 0 || Area(second) * sign <= 0 || Area(left) * sign <= 0 || Area(right) * sign <= 0)
                continue;
            var worse = Math.Max(cached[i] ??= Tilt(first), cached[j] ??= Tilt(second));
            if (worse < Degree || Math.Max(Tilt(left), Tilt(right)) >= worse - Degree ||
                !IsUpright(left, sign) || !IsUpright(right, sign) || SmallestAngle(left) < MinimumFlipAngle ||
                SmallestAngle(right) < MinimumFlipAngle)
                continue;
            var allowed = Math.Max(tolerance, Math.Max(MidpointGap(a, b), Math.Max(CentroidGap(first), CentroidGap(second))));
            if (MidpointGap(c, d) > allowed || CentroidGap(left) > allowed || CentroidGap(right) > allowed)
                continue;

            budget--;
            cached[i] = cached[j] = null;
            triangles[i] = left;
            triangles[j] = right;
            sides.Remove(e);
            sides.Add(diagonal, [i, j]);
            Retag(sides, Side.Of(a, d), j, i);
            Retag(sides, Side.Of(b, c), i, j);
            foreach (var edge in new[] { Side.Of(a, d), Side.Of(d, b), Side.Of(b, c), Side.Of(c, a) })
                if (sides.TryGetValue(edge, out var adjacent) && adjacent.Count == 2)
                    pending.Push(edge);
        }

        double Area(Triangle t) => chart[t.B].OffsetFrom(chart[t.A]).Cross(chart[t.C].OffsetFrom(chart[t.A]));
        double CentroidGap(Triangle t) => Gap(Centre(t), Average(positions[t.A], positions[t.B], positions[t.C])) ?? double.PositiveInfinity;
        double MidpointGap(int a, int b) => Gap(Mean(chart[a], chart[b]), positions[a].Midpoint(positions[b])) ?? double.PositiveInfinity;
        Point2d Centre(Triangle t) => Mean(chart[t.A], chart[t.B], chart[t.C]);
        Vector3d Normal(Triangle t) => positions[t.B].OffsetFrom(positions[t.A]).Cross(positions[t.C].OffsetFrom(positions[t.A]));
        double Tilt(Triangle t)
        {
            if (evaluate(Centre(t))?.Normal is not { } surface)
                return 0;
            // The native flip measures the raw facet cross before assigning it a direction.
            var cross = Normal(t);
            var length = Math.Sqrt(cross.LengthSquared);
            if (!(length > 1e-9 && double.IsFinite(length)))
                return 0;
            return Math.Acos(Math.Clamp(Math.Abs(cross.Divide(length).Dot(surface)), 0, 1));
        }

        bool IsUpright(Triangle t, int sign) => evaluate(Centre(t)) is { } sample &&
            (sample.Normal is not { } n || Normal(t).Dot(n) * sign > 0);
        double SmallestAngle(Triangle t)
        {
            var (a, b, c) = (positions[t.A], positions[t.B], positions[t.C]);
            return Math.Min(TriangleShapeGeometry.Angle(a, b, c),
                Math.Min(TriangleShapeGeometry.Angle(b, c, a), TriangleShapeGeometry.Angle(c, a, b)));
        }
    }

    private Point2d Mean(Point2d a, Point2d b, Point2d? c = null)
    {
        var pa = Poles(a);
        var pb = Poles(b);
        var pc = c is { } third ? Poles(third) : default;
        return new(Component(a.X, b.X, c?.X, pa.U, pb.U, pc.U), Component(a.Y, b.Y, c?.Y, pa.V, pb.V, pc.V));

        static double Component(double a, double b, double? c, bool pa, bool pb, bool pc)
        {
            var count = (pa ? 0 : 1) + (pb ? 0 : 1) + (c.HasValue && !pc ? 1 : 0);
            if (count == 0)
                return (a + b + c.GetValueOrDefault()) / (c.HasValue ? 3 : 2);
            return ((pa ? 0 : a) + (pb ? 0 : b) + (pc ? 0 : c.GetValueOrDefault())) / count;
        }
    }

    private (bool U, bool V) Poles(Point2d q)
    {
        if (!_poles.TryGetValue(q, out var known))
        {
            known = (isCollapsed(q, SurfaceParameterAxis.U), isCollapsed(q, SurfaceParameterAxis.V));
            _poles.Add(q, known);
        }
        return known;
    }

    private double? Gap(Point2d uv, Point3d chord)
    {
        if (evaluate(uv) is not { } sample)
            return null;
        var delta = sample.Position.OffsetFrom(chord);
        var gap = sample.Normal is { } normal ? Math.Abs(delta.Dot(normal)) : delta.Length;
        return double.IsFinite(gap) ? gap : null;
    }

    private static Point3d Average(Point3d a, Point3d b, Point3d c) =>
        new((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);

    private static Triangle RotateTo(Triangle t, Side side) => t.GetSide(0) == side ? t :
        t.GetSide(1) == side ? new(t.B, t.C, t.A) : new(t.C, t.A, t.B);

    private static Dictionary<Side, List<int>> Incidence(List<Triangle> triangles)
    {
        var sides = new Dictionary<Side, List<int>>();
        for (var i = 0; i < triangles.Count; i++)
            for (var j = 0; j < 3; j++)
                AddSide(sides, triangles[i].GetSide(j), i);
        return sides;
    }

    private static void AddSide(Dictionary<Side, List<int>> sides, Side side, int triangle)
    {
        if (!sides.TryGetValue(side, out var adjacent))
            sides.Add(side, adjacent = []);
        adjacent.Add(triangle);
    }

    private static void Retag(Dictionary<Side, List<int>> sides, Side side, int from, int to)
    {
        var adjacent = sides[side];
        for (var i = 0; i < adjacent.Count; i++)
            if (adjacent[i] == from)
                adjacent[i] = to;
    }

    internal readonly record struct Sample(Point3d Position, Vector3d? Normal);
    internal sealed record Result(FaceChartGrid Grid, bool Capped, bool Blocked, bool BoundaryResidual);
}
