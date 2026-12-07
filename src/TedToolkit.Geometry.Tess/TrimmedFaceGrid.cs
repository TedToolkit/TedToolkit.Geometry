// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/cutgrid.rs.

using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

internal static class TrimmedFaceGrid
{
    private const double Clearance = .35;
    private const double Snap = .25;
    private const double MinimumNormal = 2.2250738585072014e-308;

    internal static FaceChartGrid? TryCreate(List<Point2d> boundary, int[][] loops, double[] us, double[] vs,
        Vector2d scale, ReadOnlySpan<Trace> traces = default, int maximumPoints = StructuredFaceGrid.MaximumGridPoints)
    {
        if (us.Length < 2 || vs.Length < 2 || maximumPoints < 1 ||
            !(scale.X > 0 && double.IsFinite(scale.X) && scale.Y > 0 && double.IsFinite(scale.Y)))
            return null;
        var acrossU = new List<Trace>();
        var acrossV = new List<Trace>();
        foreach (var trace in traces)
            (trace.Axis == SurfaceParameterAxis.U ? acrossU : acrossV).Add(trace);
        for (var i = 0; i < 64 && (us.Length > 2 || vs.Length > 2); i++)
        {
            var cells = (us.Length + (long)acrossU.Count - 1) * (vs.Length + (long)acrossV.Count - 1);
            if (cells <= StructuredFaceGrid.MaximumGridPoints)
                break;
            var cap = (int)Math.Min(int.MaxValue, (long)us.Length * vs.Length * 9 / 10);
            NurbsMeshGrid.Thin(ref us, ref vs, cap);
        }
        var u = MergeLines(us, acrossU);
        var v = MergeLines(vs, acrossV);
        var nu = u.Positions.Length;
        var nv = v.Positions.Length;
        var cu = nu - 1;
        var cv = nv - 1;
        if ((long)cu * cv > StructuredFaceGrid.MaximumGridPoints)
            return null;

        var vertical = BuildSides(u, v.Positions, acrossU, vertical: true);
        var horizontal = BuildSides(v, u.Positions, acrossV, vertical: false);
        var layout = TryBuildRectangles(cu, cv, vertical, horizontal);
        if (layout is null)
        {
            // A trace left in the open after snapping can make a nonrectangular cell.
            Array.Fill(vertical, true);
            Array.Fill(horizontal, true);
            layout = TryBuildRectangles(cu, cv, vertical, horizontal)!;
        }

        var gx = Array.ConvertAll(u.Positions, x => x * scale.X);
        var gy = Array.ConvertAll(v.Positions, y => y * scale.Y);
        var segments = new List<(Point2d A, Point2d B)>();
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
                segments.Add((Metric(boundary[loop[i]]), Metric(boundary[loop[(i + 1) % loop.Length]])));
        var keep = ClearRectangles(gx, gy, segments, layout);
        if (Array.IndexOf(keep, true) < 0)
            return null;

        var used = new bool[nu * nv];
        for (var i = 0; i < keep.Length; i++)
        {
            if (!keep[i])
                continue;
            var (left, bottom, right, top) = layout.Rectangles[i];
            used[bottom * nu + left] = true;
            used[bottom * nu + right] = true;
            used[top * nu + right] = true;
            used[top * nu + left] = true;
        }

        var indices = new int[used.Length];
        Array.Fill(indices, -1);
        var extra = new List<Point2d>();
        var triangles = new List<Triangle>();
        var stairs = new List<(int A, int B)>();
        var polygon = new List<(int Node, bool KeptAcross)>();
        for (var i = 0; i < keep.Length; i++)
        {
            if (!keep[i])
                continue;
            var (left, bottom, right, top) = layout.Rectangles[i];
            polygon.Clear();
            for (var x = left; x < right; x++)
                AddPerimeter(x, bottom, x, bottom - 1);
            for (var y = bottom; y < top; y++)
                AddPerimeter(right, y, right, y);
            for (var x = right; x > left; x--)
                AddPerimeter(x, top, x - 1, top);
            for (var y = top; y > bottom; y--)
                AddPerimeter(left, y, left - 1, y - 1);

            if (polygon.Count == 4)
            {
                triangles.Add(new(polygon[0].Node, polygon[1].Node, polygon[2].Node));
                triangles.Add(new(polygon[0].Node, polygon[2].Node, polygon[3].Node));
            }
            else
            {
                // Keep the corners of adjacent rectangles on the perimeter of this one.
                var centre = boundary.Count + extra.Count;
                extra.Add(new(Midpoint(u.Positions[left], u.Positions[right]), Midpoint(v.Positions[bottom], v.Positions[top])));
                for (var j = 0; j < polygon.Count; j++)
                    triangles.Add(new(centre, polygon[j].Node, polygon[(j + 1) % polygon.Count].Node));
            }
            if (extra.Count > maximumPoints)
                return null;
            for (var j = 0; j < polygon.Count; j++)
                if (!polygon[j].KeptAcross)
                    stairs.Add((polygon[j].Node, polygon[(j + 1) % polygon.Count].Node));
        }

        List<Point2d> chart = [.. boundary, .. extra];
        var band = PlanarTriangulation.TriangulateBand(chart, loops, stairs, scale);
        if (band is null)
            return null;
        triangles.AddRange(band);
        foreach (var (a, b, c) in triangles)
        {
            var ab = chart[b].OffsetFrom(chart[a]);
            var ac = chart[c].OffsetFrom(chart[a]);
            if (!(ab.Cross(ac) > 0))
                return null;
        }
        return new([.. extra], [.. triangles]);

        Point2d Metric(Point2d p) => new(p.X * scale.X, p.Y * scale.Y);

        void AddPerimeter(int x, int y, int acrossX, int acrossY)
        {
            var slot = y * nu + x;
            if (!used[slot])
                return;
            if (indices[slot] < 0)
            {
                indices[slot] = boundary.Count + extra.Count;
                extra.Add(new(u.Positions[x], v.Positions[y]));
            }
            var keptAcross = acrossX >= 0 && acrossX < cu && acrossY >= 0 && acrossY < cv &&
                keep[layout.Cells[acrossY * cu + acrossX]];
            polygon.Add((indices[slot], keptAcross));
        }
    }

    private static Lines MergeLines(double[] grid, List<Trace> traces)
    {
        var positions = new List<double>(grid);
        var whole = new List<bool>(Enumerable.Repeat(true, grid.Length));
        var placed = new int[traces.Count];
        for (var i = 0; i < traces.Count; i++)
        {
            var at = traces[i].At;
            var k = Partition(grid, at, inclusive: false);
            var distance = Snap * Math.Max(MinimumNormal, grid[Math.Min(k, grid.Length - 1)] - grid[Math.Max(0, k - 1)]);
            var nearest = -1;
            for (var j = 0; j < positions.Count; j++)
            {
                var gap = Math.Abs(positions[j] - at);
                if (gap >= distance)
                    continue;
                nearest = j;
                distance = gap;
            }
            if (nearest < 0)
            {
                nearest = positions.Count;
                positions.Add(at);
                whole.Add(false);
            }
            else if (whole[nearest] && nearest != 0 && nearest != grid.Length - 1)
                positions[nearest] = at;
            placed[i] = nearest;
        }

        var order = Enumerable.Range(0, positions.Count).OrderBy(i => positions[i]).ToArray();
        var rank = new int[order.Length];
        for (var i = 0; i < order.Length; i++)
            rank[order[i]] = i;
        return new(Array.ConvertAll(order, i => positions[i]), Array.ConvertAll(order, i => whole[i]),
            Array.ConvertAll(placed, i => rank[i]));
    }

    private static bool[] BuildSides(Lines parallel, double[] across, List<Trace> traces, bool vertical)
    {
        var count = parallel.Positions.Length;
        var intervals = across.Length - 1;
        var result = new bool[count * intervals];
        var byLine = Enumerable.Range(0, traces.Count).ToLookup(i => parallel.TraceLines[i], i => traces[i]);
        for (var line = 0; line < count; line++)
        {
            var covered = byLine[line];
            for (var cell = 0; cell < intervals; cell++)
            {
                var (a, b) = (across[cell], across[cell + 1]);
                var slot = vertical ? cell * count + line : line * intervals + cell;
                result[slot] = parallel.Whole[line] || covered.Any(t => Math.Min(t.To, b) - Math.Max(t.From, a) >= .5 * (b - a));
            }
        }
        return result;
    }

    private static Layout? TryBuildRectangles(int cu, int cv, bool[] vertical, bool[] horizontal)
    {
        var nu = cu + 1;
        var cells = new int[cu * cv];
        Array.Fill(cells, -1);
        var rectangles = new List<Rectangle>();
        for (var j = 0; j < cv; j++)
            for (var i = 0; i < cu; i++)
            {
                if (cells[j * cu + i] >= 0)
                    continue;
                var right = i + 1;
                while (right < cu && !vertical[j * nu + right])
                    right++;
                var top = j + 1;
                while (top < cv && !horizontal.AsSpan(top * cu + i, right - i).Contains(true))
                    top++;
                for (var y = j; y < top; y++)
                    for (var x = i; x < right; x++)
                    {
                        ref var cell = ref cells[y * cu + x];
                        if (cell >= 0)
                            return null;
                        cell = rectangles.Count;
                    }
                rectangles.Add(new(i, j, right, top));
            }

        foreach (var (left, bottom, right, top) in rectangles)
        {
            for (var y = bottom; y < top; y++)
            {
                var row = vertical.AsSpan(y * nu, nu);
                if ((left > 0 && !row[left]) || (right < cu && !row[right]) || row[(left + 1)..right].Contains(true))
                    return null;
            }
            for (var x = left; x < right; x++)
            {
                if ((bottom > 0 && !horizontal[bottom * cu + x]) || (top < cv && !horizontal[top * cu + x]))
                    return null;
                for (var y = bottom + 1; y < top; y++)
                    if (horizontal[y * cu + x])
                        return null;
            }
        }
        return new(cells, rectangles);
    }

    private static bool[] ClearRectangles(double[] gx, double[] gy, List<(Point2d A, Point2d B)> segments, Layout layout)
    {
        var cu = gx.Length - 1;
        var cv = gy.Length - 1;
        var padding = layout.Rectangles.Select(r => Clearance * Math.Min(gx[r.Right] - gx[r.Left], gy[r.Top] - gy[r.Bottom])).ToArray();
        var maxPad = padding.Max();
        var near = new bool[cu * cv];
        foreach (var (a, b) in segments)
        {
            var (i0, i1) = Touched(gx, a.X, b.X);
            var (j0, j1) = Touched(gy, a.Y, b.Y);
            for (var j = j0; j < j1; j++)
                for (var i = i0; i < i1; i++)
                {
                    var slot = j * cu + i;
                    var pad = padding[layout.Cells[slot]];
                    if (Meets(a, b, new(gx[i] - pad, gy[j] - pad), new(gx[i + 1] + pad, gy[j + 1] + pad)))
                        near[slot] = true;
                }
        }

        var keep = new bool[layout.Rectangles.Count];
        Array.Fill(keep, true);
        var crossings = new List<double>();
        for (var j = 0; j < cv; j++)
        {
            var y = Midpoint(gy[j], gy[j + 1]);
            crossings.Clear();
            foreach (var (a, b) in segments)
                if ((a.Y > y) != (b.Y > y))
                    crossings.Add(a.X + (y - a.Y) / (b.Y - a.Y) * (b.X - a.X));
            crossings.Sort();
            var index = 0;
            for (var i = 0; i < cu; i++)
            {
                var x = Midpoint(gx[i], gx[i + 1]);
                while (index < crossings.Count && crossings[index] < x)
                    index++;
                var slot = j * cu + i;
                if (near[slot] || (index & 1) == 0)
                    keep[layout.Cells[slot]] = false;
            }
        }
        return keep;

        (int, int) Touched(double[] lines, double a, double b) =>
            (Math.Max(0, Partition(lines, Math.Min(a, b) - maxPad, inclusive: false) - 1),
             Math.Min(lines.Length - 1, Partition(lines, Math.Max(a, b) + maxPad, inclusive: true) + 1));
    }

    internal static bool Meets(Point2d a, Point2d b, Point2d lower, Point2d upper)
    {
        var first = 0d;
        var last = 1d;
        return Clip(a.X, b.X, lower.X, upper.X) && Clip(a.Y, b.Y, lower.Y, upper.Y);

        bool Clip(double start, double end, double min, double max)
        {
            var delta = end - start;
            if (delta == 0)
                return start >= min && start <= max;
            var near = (min - start) / delta;
            var far = (max - start) / delta;
            first = Math.Max(first, Math.Min(near, far));
            last = Math.Min(last, Math.Max(near, far));
            return first <= last;
        }
    }

    private static int Partition(double[] positions, double value, bool inclusive)
    {
        var low = 0;
        var high = positions.Length;
        while (low < high)
        {
            var mid = low + (high - low) / 2;
            if (positions[mid] < value || (inclusive && positions[mid] == value))
                low = mid + 1;
            else
                high = mid;
        }
        return low;
    }

    private static double Midpoint(double a, double b) => .5 * (a + b);

    internal readonly record struct Trace(SurfaceParameterAxis Axis, double At, double From, double To);
    private readonly record struct Lines(double[] Positions, bool[] Whole, int[] TraceLines);
    private readonly record struct Rectangle(int Left, int Bottom, int Right, int Top);
    private sealed record Layout(int[] Cells, List<Rectangle> Rectangles);
}
