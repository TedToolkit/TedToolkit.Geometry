// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts gap, stride, and crossing in solidcore/src/teeth/mesh.rs.

using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

public sealed partial class ToothBody
{
    /// <summary>The chord comparison budget for one clearance measurement.</summary>
    public const long MaximumGapComparisons = 400_000_000;

    /// <summary>Measures the least signed clearance to another placed boundary within a finite search reach.</summary>
    /// <param name="other">The other part in the same coordinate system.</param>
    /// <param name="reach">The positive search distance, greater than 1e-9 times one plus the largest coordinate magnitude.</param>
    /// <returns>The least sampled clearance, with negative values for penetration, or null when no clearance was found within reach.</returns>
    /// <remarks>Each boundary is sampled along its chords. If samples miss a penetration at a crossing, the measurement probes on both sides of the crossing.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The search reach is outside the supported range.</exception>
    /// <exception cref="ToothMeasurementException">A boundary is nonfinite or exceeds the comparison budget.</exception>
    public ToothGap? MeasureGap(ToothBody other, double reach)
    {
        ArgumentNullException.ThrowIfNull(other);
        ValidateReach(reach);
        var lowX = double.PositiveInfinity;
        var lowY = double.PositiveInfinity;
        var highX = double.NegativeInfinity;
        var highY = double.NegativeInfinity;
        var size = 0d;
        IncludeBoundary(this);
        IncludeBoundary(other);
        var finest = 1e-9 * (1 + size);
        if (!(reach > finest))
            throw new ArgumentOutOfRangeException(nameof(reach), "Reach is too small for the scale of the placed parts.");
        reach = Math.Min(reach, 2 * double.Hypot(highX - lowX, highY - lowY) + finest);

        var first = new ToothChordGrid(this, reach);
        var second = new ToothChordGrid(other, reach);
        var stride = GetStride(this, other, reach);
        var candidates = new List<int>();
        ToothGap? least = null;
        Search(first, second, stride, reach, candidates, ref least);
        Search(second, first, stride, reach, null, ref least);
        if (least is not { Distance: < 0 })
            least = SearchCrossings(first, second, candidates, Math.Min(stride, reach), reach) ?? least;
        return least;

        void IncludeBoundary(ToothBody body)
        {
            foreach (var point in body.Boundary)
            {
                if (!point.IsFinite)
                    throw new ToothMeasurementException(ToothMeasurementRefusal.NonfiniteBoundary);
                lowX = Math.Min(lowX, point.X);
                lowY = Math.Min(lowY, point.Y);
                highX = Math.Max(highX, point.X);
                highY = Math.Max(highY, point.Y);
                size = Math.Max(size, Math.Max(Math.Abs(point.X), Math.Abs(point.Y)));
            }
        }
    }

    internal static void ValidateReach(double reach)
    {
        if (!(reach > 0 && reach <= ToothOutline.MaximumLength))
            throw new ArgumentOutOfRangeException(nameof(reach));
    }

    internal static double CountSamples(ToothBody first, ToothBody second, double reach)
    {
        var stride = GetStride(first, second, reach);
        return Count(second, stride, Count(first, stride, 0));

        static double Count(ToothBody body, double stride, double count)
        {
            for (var i = 0; i < body.Boundary.Length; i++)
                count += Math.Max(1, Math.Ceiling(Distance(body.Boundary[i], body.GetPoint(i + 1)) / stride));
            return count;
        }
    }

    private static double GetStride(ToothBody first, ToothBody second, double reach)
    {
        var total = AddLength(first, 0);
        total = AddLength(second, total);
        var budget = 4d * (first.Boundary.Length + second.Boundary.Length) + 1_000_000;
        return Math.Max(reach, total / budget);

        static double AddLength(ToothBody body, double total)
        {
            for (var i = 0; i < body.Boundary.Length; i++)
                total += Distance(body.Boundary[i], body.GetPoint(i + 1));
            return total;
        }
    }

    private static void Search(ToothChordGrid from, ToothChordGrid onto, double stride, double reach,
        List<int>? candidates, ref ToothGap? least)
    {
        (int Chord, double Distance, Point2d Point)? previous = null;
        (double Distance, Point2d Point)? opening = null;
        for (var i = 0; i < from.PointCount; i++)
        {
            var start = from.GetPoint(i);
            var end = from.GetPoint(i + 1);
            var chord = end.OffsetFrom(start);
            var count = (int)Math.Max(1, Math.Ceiling(Distance(start, end) / stride));
            for (var j = 0; j < count; j++)
            {
                var at = start.Along(chord, (double)j / count);
                var found = onto.FindNearest(at, reach);
                if (found is { } hit)
                {
                    Consider(ref least, hit.Distance, at);
                    if (hit.Distance >= 0 && hit.Distance * hit.Distance + stride * stride / 4 > reach * reach &&
                        from.FindNearest(hit.At, reach) is { Distance: < 0 } back)
                        Consider(ref least, back.Distance, hit.At);
                }
                if (candidates is not null)
                {
                    var distance = Math.Abs(found?.Distance ?? double.PositiveInfinity);
                    if (previous is { } prior)
                        NoteCandidate(candidates, prior, distance, at, stride > reach);
                    previous = (i, distance, at);
                    opening ??= (distance, at);
                }
            }
            CheckWork(from, onto);
        }
        if (candidates is not null && previous is { } last && opening is { } first)
            NoteCandidate(candidates, last, first.Distance, first.Point, stride > reach);
    }

    private static void NoteCandidate(List<int> candidates, (int Chord, double Distance, Point2d Point) previous, double distance,
        Point2d at, bool includeEveryChord)
    {
        if ((includeEveryChord || previous.Distance + distance <= Distance(previous.Point, at) * (1 + 1e-9)) &&
            (candidates.Count == 0 || candidates[^1] != previous.Chord))
            candidates.Add(previous.Chord);
    }

    private static ToothGap? SearchCrossings(ToothChordGrid first, ToothChordGrid second, List<int> candidates, double step, double reach)
    {
        var crossings = 0;
        var neighbours = new List<int>();
        foreach (var index in candidates)
        {
            var p = first.GetPoint(index);
            var q = first.GetPoint(index + 1);
            second.GetChordsAlong(p, q, neighbours);
            foreach (var j in neighbours)
            {
                var u = second.GetPoint(j);
                var v = second.GetPoint(j + 1);
                if (!TryGetCrossing(p, q, u, v, out var crossing))
                    continue;
                for (var halving = 0; halving <= 14; halving++)
                {
                    var offset = Math.ScaleB(step, -halving);
                    ToothGap? deepest = null;
                    ProbeBeside(second, crossing, p, q, offset, reach, ref deepest);
                    ProbeBeside(first, crossing, u, v, offset, reach, ref deepest);
                    if (deepest is not null)
                        return deepest;
                }
                if (++crossings >= 4_096)
                    return null;
            }
            CheckWork(first, second);
        }
        return null;
    }

    private static bool TryGetCrossing(Point2d p, Point2d q, Point2d u, Point2d v, out Point2d crossing)
    {
        var first = q.OffsetFrom(p);
        var second = v.OffsetFrom(u);
        var pSide = second.Cross(p.OffsetFrom(u));
        var qSide = second.Cross(q.OffsetFrom(u));
        var uSide = first.Cross(u.OffsetFrom(p));
        var vSide = first.Cross(v.OffsetFrom(p));
        crossing = default;
        if (!(pSide * qSide < 0 && uSide * vSide < 0))
            return false;
        crossing = p.Along(first, pSide / (pSide - qSide));
        return true;
    }

    private static void ProbeBeside(ToothChordGrid onto, Point2d crossing, Point2d from, Point2d to, double step, double reach,
        ref ToothGap? deepest)
    {
        var length = Distance(from, to);
        if (!(length > 0))
            return;
        var atCrossing = Distance(from, crossing);
        var chord = to.OffsetFrom(from);
        Probe(atCrossing - step, ref deepest);
        Probe(atCrossing + step, ref deepest);

        void Probe(double along, ref ToothGap? least)
        {
            if (!(along >= 0 && along <= length))
                return;
            var point = new Point2d(from.X + chord.X * along / length, from.Y + chord.Y * along / length);
            if (onto.FindNearest(point, reach) is { Distance: < 0 } found)
                Consider(ref least, found.Distance, point);
        }
    }

    private static void Consider(ref ToothGap? least, double distance, Point2d point)
    {
        if (least is not { } current || distance < current.Distance)
            least = new(distance, point);
    }

    private static void CheckWork(ToothChordGrid first, ToothChordGrid second)
    {
        if (first.Work + second.Work > MaximumGapComparisons)
            throw new ToothMeasurementException(ToothMeasurementRefusal.TooManyComparisons);
    }
}
