// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCompositeCurve::BuildCompositesFromCurves and sm_FlushCrv in USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class CompositeCurve3d
{
    /// <summary>Assembles unordered bounded splines into oriented open chains and closed loops.</summary>
    /// <param name="curves">Source splines indexed in tie-breaking order. Each input occurrence is used at most once.</param>
    /// <param name="samePointTolerance">A finite positive distance. Gaps strictly below it are retained as joints.</param>
    /// <param name="lineBridgeTolerance">Zero disables straight bridges. Otherwise this finite distance must exceed
    /// <paramref name="samePointTolerance"/> and bridges can fill gaps strictly below it.</param>
    /// <returns>The composites in seed order. An isolated spline with sampled length below
    /// <paramref name="samePointTolerance"/> is omitted.</returns>
    /// <remarks>
    /// Each seed is the first unplaced input and begins forward. The builder extends the end first, then the
    /// start, choosing the closest available endpoint at each step. It partitions at gaps at the join limit
    /// and tests each resulting chain for closure. Source domains and control nets are preserved.
    /// </remarks>
    /// <exception cref="ArgumentException">A source spline is null or has a natural domain with nonfinite width.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled position, length, or composite parameter grid cannot be represented.</exception>
    public static CompositeCurve3d[] BuildFromCurves(ReadOnlySpan<BSplineCurve> curves, double samePointTolerance = 1e-5,
        double lineBridgeTolerance = 0)
    {
        if (!(samePointTolerance > 0 && double.IsFinite(samePointTolerance)))
            throw new ArgumentOutOfRangeException(nameof(samePointTolerance));
        if (!(lineBridgeTolerance == 0 || lineBridgeTolerance > samePointTolerance && double.IsFinite(lineBridgeTolerance)))
            throw new ArgumentOutOfRangeException(nameof(lineBridgeTolerance));
        if (curves.IsEmpty)
            return [];

        var endpoints = new (Point3d Start, Point3d End)[curves.Length];
        for (var i = 0; i < endpoints.Length; i++)
        {
            var curve = curves[i];
            if (curve is null || !double.IsFinite(curve.DomainEnd - curve.DomainStart))
                throw new ArgumentException("Each input requires a spline with a finite natural domain width.", nameof(curves));
            endpoints[i] = (curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd));
            if (!endpoints[i].Start.IsFinite || !endpoints[i].End.IsFinite)
                throw new ArithmeticException("A source endpoint exceeds the finite coordinate range.");
        }

        var joinLimit = Math.Max(samePointTolerance, lineBridgeTolerance);
        var used = new bool[curves.Length];
        var result = new List<CompositeCurve3d>();
        for (var seed = 0; seed < endpoints.Length; seed++)
        {
            if (used[seed])
                continue;
            used[seed] = true;
            var order = new LinkedList<OrientedCurveIndex>();
            order.AddLast(new OrientedCurveIndex(seed, Reversed: false));
            Extend(order, prepend: false);
            Extend(order, prepend: true);

            var segments = new List<CompositeCurveSegment>();
            var chainStart = Start(order.First!.Value);
            for (var node = order.First; node is not null; node = node.Next)
            {
                var segment = node.Value;
                var curve = curves[segment.CurveIndex];
                var end = End(segment);
                var following = node.Next;
                var next = following is null ? chainStart : Start(following.Value);
                var gap = next.OffsetFrom(end).Length;
                var finishes = following is null || gap >= joinLimit;
                if (finishes && following is not null)
                {
                    next = chainStart;
                    gap = next.OffsetFrom(end).Length;
                }
                var closed = finishes && gap < joinLimit;

                if (!finishes || segments.Count != 0 || curve.ApproximateLength() >= samePointTolerance)
                {
                    if ((closed || !finishes) && gap >= samePointTolerance)
                    {
                        segments.Add(new(curve, segment.Reversed, GapToNext: 0));
                        segments.Add(new(new LineSegment3d(end, next).ToBSplineCurve(), GapToNext: 0));
                    }
                    else
                        segments.Add(new(curve, segment.Reversed, closed || !finishes ? gap : null));
                }

                if (!finishes)
                    continue;
                if (segments.Count != 0)
                {
                    result.Add(new(CollectionsMarshal.AsSpan(segments), closed));
                    segments.Clear();
                }
                if (following is not null)
                    chainStart = Start(following.Value);
            }
        }
        return result.ToArray();

        Point3d Start(OrientedCurveIndex use)
        {
            var ends = endpoints[use.CurveIndex];
            return use.Reversed ? ends.End : ends.Start;
        }

        Point3d End(OrientedCurveIndex use)
        {
            var ends = endpoints[use.CurveIndex];
            return use.Reversed ? ends.Start : ends.End;
        }

        void Extend(LinkedList<OrientedCurveIndex> order, bool prepend)
        {
            var anchor = prepend ? Start(order.First!.Value) : End(order.Last!.Value);
            while (true)
            {
                var best = -1;
                var nearestEnd = false;
                var distance = double.PositiveInfinity;
                for (var i = 0; i < endpoints.Length; i++)
                {
                    if (used[i])
                        continue;
                    var (start, end) = endpoints[i];
                    Consider(start, i, atEnd: false);
                    Consider(end, i, atEnd: true);
                }

                if (best < 0 || distance > joinLimit)
                    return;
                used[best] = true;
                var segment = new OrientedCurveIndex(best, Reversed: nearestEnd != prepend);
                if (prepend)
                    order.AddFirst(segment);
                else
                    order.AddLast(segment);
                anchor = prepend ? Start(segment) : End(segment);

                void Consider(Point3d point, int index, bool atEnd)
                {
                    var gap = point.OffsetFrom(anchor).Length;
                    if (gap < distance)
                    {
                        best = index;
                        nearestEnd = atEnd;
                        distance = gap;
                    }
                }
            }
        }
    }
}
