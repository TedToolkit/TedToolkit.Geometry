// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts modeled circular rounds and the certified growth search in SolidCore's blend/blend_setback/scale.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SetbackScaleResult(double Scale, int Attempts, SetbackGraphWork Work);

internal static class SetbackScale
{
    internal static SetbackScaleResult Find(SetbackFace[] faces, SetbackEdge[] edges, double[] setbacks, double[]? maximum = null)
    {
        if (edges.Length < 3 || faces.Length != edges.Length || setbacks.Length != edges.Length)
            throw new ArgumentException("A setback search needs at least three straight edges and as many planes and setbacks.", nameof(edges));
        if (maximum is not null && maximum.Length != setbacks.Length)
            throw new ArgumentException("Provide one maximum setback per edge.", nameof(maximum));

        var planes = Array.ConvertAll(faces, face => face.Surface is PlanarSurface3d plane
            ? new SetbackSupportPlane(plane.Origin, face.OutwardNormal)
            : throw new ArgumentException("The setback search requires planar supports.", nameof(faces)));
        var vertex = SetbackGraphBoundary.ReadOrigin(planes);
        var size = 0d;
        foreach (var setback in setbacks)
        {
            if (!(setback > 0 && double.IsFinite(setback)))
                throw new ArgumentOutOfRangeException(nameof(setbacks), "The setbacks must be positive and finite.");
            size = Math.Max(size, setback);
        }
        if (maximum is not null)
            foreach (var limit in maximum)
                if (!(limit > 0))
                    throw new ArgumentOutOfRangeException(nameof(maximum), "The maximum setbacks must be positive.");

        var attempts = 0;
        var work = default(SetbackGraphWork);
        const int unit = 1000;
        if (Certifies(unit))
            return new(1, attempts, work);
        if (!Certifies(2 * unit))
            return new(0, attempts, work);

        // Both final neighbors have been tested. Convexity across the whole grid need not be monotone.
        return new((double)BisectThousandths(unit, 2 * unit, Certifies) / unit, attempts, work);

        bool Certifies(int step)
        {
            attempts++;
            var scale = (double)step / unit;
            var stations = At(setbacks, scale, maximum);
            var rounds = ModelRounds(vertex, planes, edges, stations);
            var tolerance = 1e-9 * (1 + scale * size);
            var cycle = SetbackCorner.ReadCycle(faces, rounds, 1, tolerance);
            var boundary = SetbackGraphBoundary.Create(faces, rounds, cycle, tolerance);
            var fill = SetbackPlanarGraph.Create(boundary, tolerance, out var attempt, out var uncertified);
            work = work.Accumulate(attempt);
            if (fill is null && !uncertified)
                throw new ArithmeticException("The setback candidate could not be evaluated.");
            return fill is not null;
        }
    }

    internal static int BisectThousandths(int low, int high, Func<int, bool> certifies)
    {
        while (high - low > 1)
        {
            var mid = (low + high) / 2;
            if (certifies(mid))
                high = mid;
            else
                low = mid;
        }
        return high;
    }

    internal static int? FindSmallestGrowth(Func<int, bool> certifies) =>
        certifies(2000) ? BisectThousandths(1000, 2000, certifies) : null;

    internal static double? FindLargestClear(double[] stations, SetbackDistances[] distances, double tolerance, Func<double, bool> isClear)
    {
        var least = 0d;
        var longest = 0d;
        for (var i = 0; i < stations.Length; i++)
        {
            least = Math.Max(least, distances[i].Minimum / stations[i]);
            longest = Math.Max(longest, stations[i]);
        }
        if (!(least < 1))
            return null;
        const int grid = 1000;
        var low = Math.Max(1, (int)Math.Ceiling(grid * least));
        if (low >= grid || !isClear((double)low / grid))
            return null;
        var high = BisectThousandths(low, grid, step => !isClear((double)step / grid));
        var clear = (double)(high - 1) / grid;
        var blocked = (double)high / grid;
        for (var i = 0; i < 30 && (blocked - clear) * longest > tolerance; i++)
        {
            var middle = double.Lerp(clear, blocked, .5);
            if (isClear(middle))
                clear = middle;
            else
                blocked = middle;
        }
        return clear;
    }

    internal static double[] At(double[] setbacks, double scale, double[]? maximum)
    {
        var stations = new double[setbacks.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var scaled = setbacks[i] * scale;
            stations[i] = maximum is null ? scaled : Math.Min(scaled, maximum[i]);
        }
        return stations;
    }

    private static SetbackRound[] ModelRounds(Point3d vertex, ReadOnlySpan<SetbackSupportPlane> planes,
        ReadOnlySpan<SetbackEdge> edges, ReadOnlySpan<double> stations)
    {
        var rounds = new SetbackRound[edges.Length];
        Span<Point3d> controls = stackalloc Point3d[6];
        Span<double> weights = stackalloc double[6];
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var (f, g) = (edge.FirstFace, edge.SecondFace);
            if ((uint)f >= planes.Length || (uint)g >= planes.Length || f == g ||
                !(edge.Radius > 0 && double.IsFinite(edge.Radius)) || !edge.Away.TryNormalizeDirection(out var away))
                throw new ArgumentException("Each straight edge needs a direction, a positive radius, and two distinct support planes.", nameof(edges));

            var nf = planes[f].Normal;
            var ng = planes[g].Normal;
            var side = 0d;
            for (var j = 0; j < edges.Length; j++)
                if (j != i && (edges[j].FirstFace == g || edges[j].SecondFace == g))
                    side = edges[j].Away.Dot(nf);
            if (side == 0)
                throw new ArgumentException("Each face must share another edge of the corner.", nameof(edges));
            var signedRadius = Math.CopySign(edge.Radius, side);
            var opening = 1 + nf.Dot(ng);
            if (!(opening > 1e-9))
                throw new ArgumentException("An edge's support planes fold onto each other.", nameof(edges));

            var shift = nf.Add(ng).Scale(signedRadius / opening);
            var station = stations[i];
            var end = station + 2 * edge.Radius;
            var weight = Math.Sqrt(opening * .5);
            for (var row = 0; row < 2; row++)
            {
                var point = vertex.Along(away, row == 0 ? station : end);
                var center = point.Along(shift, 1);
                var start = row * 3;
                controls[start] = center.Along(nf, -signedRadius);
                controls[start + 1] = point;
                controls[start + 2] = center.Along(ng, -signedRadius);
                weights[start] = weights[start + 2] = 1;
                weights[start + 1] = weight;
            }

            var surface = new BSplineSurface(1, 2, controls, [station, station, end, end], [0, 0, 0, 1, 1, 1], weights);
            rounds[i] = new(surface, SurfaceParameterAxis.U, station, CornerAbove: false);
        }
        return rounds;
    }
}
