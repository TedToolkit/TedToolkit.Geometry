// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the B-spline leaf construction in curve/curve/p5.rs and curve/curve_cache.rs,
// and the endpoint-coincidence case of curve/curve/p6.rs through p8.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal readonly record struct NativeBoundaryContact(double SourceStart, double SourceEnd,
        double TargetStart, double TargetEnd, double StartGap, double EndGap);

    /// <summary>Reads a near-coincident circular boundary range starting at the source limit.</summary>
    /// <remarks>The caller has a tight isolated contact at the bounded source start. That start
    /// is a curve end for the native range classifier. This case uses a single native leaf pair,
    /// a shorter source arc, and two distinct planes carrying circles with the same center and radius.</remarks>
    internal bool TryReadNativeBoundaryContact(BSplineCurve target, ParameterInterval sourceInterval,
        ParameterInterval targetInterval, double tolerance, SplineCurveIntersection start,
        out NativeBoundaryContact contact)
    {
        const double zero = 1e-12;
        contact = default;
        if (Degree != 2 || target.Degree != 2 || Weights.IsEmpty || target.Weights.IsEmpty ||
            !(tolerance > 0) || Math.Abs(sourceInterval.Min - start.FirstParameter) > zero * (1 + Math.Abs(sourceInterval.Min)) ||
            !(targetInterval.Min < start.SecondParameter && start.SecondParameter < targetInterval.Max) ||
            start.Distance > tolerance / 100)
            return false;

        var source = Extract(sourceInterval);
        var atStart = source.Evaluate(sourceInterval.Min);
        var exact = zero * (1 + atStart.MaximumMagnitude);
        if (!source.TryReadOffsetCircle(exact, out var firstCircle, out var angle) || angle > Math.PI / 2 + zero ||
            !target.TryReadOffsetCircle(exact, out var secondCircle, out _) ||
            firstCircle.Center.OffsetFrom(secondCircle.Center).Length > exact ||
            Math.Abs(firstCircle.Radius - secondCircle.Radius) > exact ||
            firstCircle.Frame.ZAxis.Cross(secondCircle.Frame.ZAxis).Length <= zero)
            return false;

        var sourceLength = ApproximateNativeBoundaryLength(source, sourceInterval);
        var targetLength = ApproximateNativeBoundaryLength(target, targetInterval);
        var sourceLeaves = ReadNativeBoundaryLeaves(source);
        var targetLeaves = ReadNativeBoundaryLeaves(target);
        if (sourceLeaves.Count == 0)
            return false;

        var foundRange = false;
        foreach (var leaf in targetLeaves)
        {
            if (!leaf.Contains(start.SecondParameter, zero * (1 + Math.Abs(start.SecondParameter))))
                continue;
            if (!ReadCoincidentPair(source, sourceLeaves[0], target, leaf, tolerance, out var range))
                continue;
            var sourceZero = 10_000 * zero * (1 + Math.Max(Math.Abs(sourceInterval.Min), Math.Abs(sourceInterval.Max)));
            var targetZero = 10_000 * zero * (1 + Math.Max(Math.Abs(targetInterval.Min), Math.Abs(targetInterval.Max)));
            if (Math.Abs(range.SourceStart - sourceInterval.Min) > sourceZero || range.StartGap > tolerance / 100 ||
                range.SourceEnd - range.SourceStart < sourceZero || Math.Abs(range.TargetEnd - range.TargetStart) < targetZero ||
                range.SourceEnd >= sourceInterval.Max ||
                ApproximateNativeBoundaryLength(source, new(range.SourceStart, range.SourceEnd)) <=
                    Math.Min(sourceLength, targetLength) / 10)
                continue;

            // A second qualifying source leaf belongs to native inter-leaf merge, outside this single-leaf path.
            if (sourceLeaves.Count > 1 && targetLeaves.Any(next =>
                    ReadCoincidentPair(source, sourceLeaves[1], target, next, tolerance, out var following) &&
                    following.SourceEnd > following.SourceStart &&
                    Math.Abs(following.TargetEnd - following.TargetStart) >= targetZero))
                return false;
            if (foundRange)
                return false;
            contact = range;
            foundRange = true;
        }
        return foundRange;
    }

    private static List<ParameterInterval> ReadNativeBoundaryLeaves(BSplineCurve curve)
    {
        const double zero = 1e-12;
        const double angleTolerance = 15 * Math.PI / 180;
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var naturalKnots = curve.Knots.ToArray().Where(knot => interval.Contains(knot)).ToArray();
        var knots = naturalKnots.Distinct().ToArray();
        var length = ApproximateNativeBoundaryLength(curve, interval);
        // The cache uses all natural knots, including their repeats, to choose chord height.
        var chordHeight = length / Math.Min(250, 30 * (naturalKnots.Length - 1));
        var result = new List<ParameterInterval>();
        for (var i = 1; i < knots.Length; i++)
            Subdivide(new(knots[i - 1], knots[i]));
        return result;

        void Subdivide(ParameterInterval span)
        {
            var controls = curve.Extract(span).ControlPoints;
            var origin = controls[0];
            var chord = controls[^1].OffsetFrom(origin);
            var before = default(Vector3d);
            var turning = 0d;
            var exceeds = false;
            if (chord.LengthSquared > zero * zero)
                for (var i = 1; i < controls.Length; i++)
                {
                    var delta = controls[i].OffsetFrom(origin);
                    var height = delta.Subtract(chord.Scale(delta.Dot(chord) / chord.LengthSquared));
                    if (height.LengthSquared > chordHeight * chordHeight)
                    {
                        exceeds = true;
                        break;
                    }
                    var edge = controls[i].OffsetFrom(controls[i - 1]);
                    if (edge.Length < zero * (1 + controls[i].MaximumMagnitude))
                        continue;
                    var unit = edge.Scale(1 / edge.Length);
                    if (before.LengthSquared > zero * zero)
                        turning += Math.Acos(Math.Clamp(unit.Dot(before), -1, 1));
                    before = unit;
                    if (turning > angleTolerance)
                    {
                        exceeds = true;
                        break;
                    }
                }

            if (!exceeds || span.Length / 2 < .0001 * interval.Length || span.Length < 1e-6)
            {
                result.Add(span);
                return;
            }
            Subdivide(new(span.Min, span.Midpoint));
            Subdivide(new(span.Midpoint, span.Max));
        }
    }

    private static bool ReadCoincidentPair(BSplineCurve source, ParameterInterval sourceLeaf, BSplineCurve target,
        ParameterInterval targetLeaf, double tolerance, out NativeBoundaryContact range)
    {
        const double zero = 1e-12;
        range = default;
        var feet = new List<(double Source, double Target, double Gap)>(4);
        var closest = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
        DropSource(sourceLeaf.Min);
        DropTarget(targetLeaf.Min, insertBeforeLast: false);
        DropTarget(targetLeaf.Max, insertBeforeLast: true);
        DropSource(sourceLeaf.Max);
        if (feet.Count < 2)
            return false;

        var first = feet[0];
        var last = feet[^1];
        if (last.Source - first.Source < zero * (1 + Math.Abs(last.Source)) ||
            Math.Abs(last.Target - first.Target) < zero * (1 + Math.Max(Math.Abs(first.Target), Math.Abs(last.Target))))
            return false;
        var domain = new ParameterInterval(first.Source, last.Source);
        var verificationPoints = Math.Max(source.Degree, target.Degree) + 3;
        for (var i = 0; i < verificationPoints; i++)
        {
            var t = first.Target + (last.Target - first.Target) * (i / (double)(verificationPoints - 1));
            var drops = source.SolvePointInSpans(target.Evaluate(t), closest, domain);
            if (drops.Length == 0 || drops[0].Distance > tolerance)
                return false;
        }
        range = new(first.Source, last.Source, first.Target, last.Target, first.Gap, last.Gap);
        return true;

        void DropSource(double t)
        {
            var hits = target.SolvePointInSpans(source.Evaluate(t), closest, targetLeaf);
            if (hits.Length != 0 && hits[0].Distance < tolerance)
                feet.Add((t, hits[0].Parameters.Min, hits[0].Distance));
        }

        void DropTarget(double t, bool insertBeforeLast)
        {
            var hits = source.SolvePointInSpans(target.Evaluate(t), closest, sourceLeaf);
            if (hits.Length == 0 || !(hits[0].Distance < tolerance))
                return;
            var pair = (Source: hits[0].Parameters.Min, Target: t, Gap: hits[0].Distance);
            if (insertBeforeLast && feet.Count != 0 && pair.Source < feet[^1].Source)
                feet.Insert(feet.Count - 1, pair);
            else
                feet.Add(pair);
        }
    }

    private static double ApproximateNativeBoundaryLength(BSplineCurve curve, ParameterInterval interval)
    {
        var previous = curve.Evaluate(interval.Min);
        var length = 0d;
        for (var i = 1; i <= 5; i++)
        {
            var point = curve.Evaluate(i == 5 ? interval.Max : interval.Min + (interval.Max - interval.Min) * (i / 5d));
            length += point.OffsetFrom(previous).Length;
            previous = point;
        }
        return length;
    }
}
