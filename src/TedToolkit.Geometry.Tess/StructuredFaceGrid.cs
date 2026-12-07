// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/grid.rs.

using System.Numerics;
using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

internal sealed class StructuredFaceGrid
{
    internal const int MaximumGridPoints = 150_000;

    private readonly Point2d[] _boundary;
    // V min, U max, V max, U min, each increasing along its axis.
    private readonly int[][] _sides;

    private StructuredFaceGrid(Point2d[] boundary, Bounds2d domain, int[][] sides)
    {
        _boundary = boundary;
        Domain = domain;
        _sides = sides;
    }

    internal Bounds2d Domain { get; }

    internal static StructuredFaceGrid? TryCreate(Point2d[] boundary)
    {
        if (boundary.Length < 4)
            return null;
        var domain = new Bounds2d(boundary.Min(p => p.X), boundary.Min(p => p.Y),
            boundary.Max(p => p.X), boundary.Max(p => p.Y));
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            return null;

        var masks = new uint[boundary.Length];
        var corners = new List<int>(4);
        var uEpsilon = domain.Width * 1e-7;
        var vEpsilon = domain.Height * 1e-7;
        for (var i = 0; i < boundary.Length; i++)
        {
            var point = boundary[i];
            if (!point.IsFinite)
                return null;
            var mask = 0u;
            if (Math.Abs(point.Y - domain.Min.Y) <= vEpsilon)
                mask |= 1;
            if (Math.Abs(point.X - domain.Max.X) <= uEpsilon)
                mask |= 2;
            if (Math.Abs(point.Y - domain.Max.Y) <= vEpsilon)
                mask |= 4;
            if (Math.Abs(point.X - domain.Min.X) <= uEpsilon)
                mask |= 8;
            if (mask == 0)
                return null;
            masks[i] = mask;
            if (BitOperations.PopCount(mask) == 2)
                corners.Add(i);
        }
        if (corners.Count != 4)
            return null;

        var sides = new int[4][];
        for (var i = 0; i < corners.Count; i++)
        {
            var start = corners[i];
            var end = corners[(i + 1) % corners.Count];
            var length = end > start ? end - start : boundary.Length - start + end;
            var chain = new int[length + 1];
            var common = 15u;
            var index = start;
            for (var j = 0; j < chain.Length; j++)
            {
                chain[j] = index;
                common &= masks[index];
                index = (index + 1) % boundary.Length;
            }
            if (common == 0)
                return null;
            var side = BitOperations.TrailingZeroCount(common);
            if (sides[side] is not null)
                return null;
            var alongU = (side & 1) == 0;
            if (Coordinate(boundary[chain[0]], alongU) > Coordinate(boundary[chain[^1]], alongU))
                Array.Reverse(chain);
            for (var j = 1; chain.Length > 2 && j < chain.Length; j++)
                if (Coordinate(boundary[chain[j - 1]], alongU) >= Coordinate(boundary[chain[j]], alongU))
                    return null;
            sides[side] = chain;
        }
        return new(boundary, domain, sides);
    }

    internal double[]? AlignedLines(bool alongU)
    {
        var (first, second) = alongU ? (_sides[0], _sides[2]) : (_sides[1], _sides[3]);
        if (first.Length < 3 || first.Length != second.Length)
            return null;
        var range = alongU ? Domain.U : Domain.V;
        var epsilon = range.Length * 1e-9;
        var aligned = new List<double>(first.Length - 2);
        for (var i = 0; i < first.Length; i++)
        {
            var x = Coordinate(_boundary[first[i]], alongU);
            var y = Coordinate(_boundary[second[i]], alongU);
            if (Math.Abs(x - y) > epsilon)
                return null;
            if (x > range.Min + epsilon && x < range.Max - epsilon)
                aligned.Add(x);
        }
        return [.. aligned];
    }

    internal Triangle[]? Strip(bool alongU)
    {
        var (low, high, crossLow, crossHigh) = alongU ? (0, 2, 3, 1) : (3, 1, 0, 2);
        if (_sides[crossLow].Length != 2 || _sides[crossHigh].Length != 2)
            return null;
        var triangles = new List<Triangle>(_boundary.Length - 2);
        Zip(_boundary, _sides[low], _sides[high], alongU, flip: !alongU, triangles);
        return HasPositiveAreas(_boundary, triangles) ? [.. triangles] : null;
    }

    internal static double[] InteriorLines(double[] prepared, ParameterInterval range) =>
        prepared.Length == 2 ? [range.Midpoint] : prepared[1..^1];

    internal FaceChartGrid? Triangulate(double[] us, double[] vs)
    {
        var count = (long)us.Length * vs.Length;
        if (count == 0 || count > MaximumGridPoints)
            return null;
        var uv = new Point2d[_boundary.Length + (int)count];
        _boundary.CopyTo(uv, 0);
        int Index(int u, int v) => _boundary.Length + v * us.Length + u;
        for (var v = 0; v < vs.Length; v++)
            for (var u = 0; u < us.Length; u++)
                uv[Index(u, v)] = new(us[u], vs[v]);

        var triangles = new List<Triangle>(_boundary.Length + 2 * (int)count - 2);
        for (var v = 0; v + 1 < vs.Length; v++)
        {
            for (var u = 0; u + 1 < us.Length; u++)
            {
                var a = Index(u, v);
                var b = Index(u + 1, v);
                var c = Index(u + 1, v + 1);
                var d = Index(u, v + 1);
                triangles.Add(new(a, b, c));
                triangles.Add(new(a, c, d));
            }
        }
        var front = new int[us.Length];
        var back = new int[us.Length];
        for (var i = 0; i < us.Length; i++)
        {
            front[i] = Index(i, 0);
            back[i] = Index(i, vs.Length - 1);
        }
        var left = new int[vs.Length];
        var right = new int[vs.Length];
        for (var j = 0; j < vs.Length; j++)
        {
            left[j] = Index(0, j);
            right[j] = Index(us.Length - 1, j);
        }
        Zip(uv, _sides[0], front, alongU: true, flip: false, triangles);
        Zip(uv, _sides[1], right, alongU: false, flip: false, triangles);
        Zip(uv, _sides[2], back, alongU: true, flip: true, triangles);
        Zip(uv, _sides[3], left, alongU: false, flip: true, triangles);
        return HasPositiveAreas(uv, triangles) ? new(uv[_boundary.Length..], [.. triangles]) : null;
    }

    private void Zip(Point2d[] points, int[] outer, int[] inner, bool alongU, bool flip, List<Triangle> triangles)
    {
        var epsilon = (alongU ? Domain.Width : Domain.Height) * 1e-9;
        var a = 0;
        var b = 0;
        while (a + 1 < outer.Length || b + 1 < inner.Length)
        {
            // Advancing the outer chain at a tie keeps diagonals stable under coordinate roundoff.
            var advanceOuter = a + 1 < outer.Length && (b + 1 == inner.Length ||
                Coordinate(points[outer[a + 1]], alongU) <= Coordinate(points[inner[b + 1]], alongU) + epsilon);
            var second = advanceOuter ? outer[a + 1] : inner[b + 1];
            triangles.Add(flip ? new(outer[a], inner[b], second) : new(outer[a], second, inner[b]));
            if (advanceOuter)
                a++;
            else
                b++;
        }
    }

    private static double Coordinate(Point2d point, bool alongU) => alongU ? point.X : point.Y;

    private static bool HasPositiveAreas(Point2d[] points, List<Triangle> triangles)
    {
        foreach (var (a, b, c) in triangles)
        {
            var ab = points[b].OffsetFrom(points[a]);
            var ac = points[c].OffsetFrom(points[a]);
            if (!(ab.Cross(ac) > 0))
                return false;
        }
        return true;
    }
}

internal sealed record FaceChartGrid(Point2d[] Interior, Triangle[] Triangles);
