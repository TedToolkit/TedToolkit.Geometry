// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts joint_kind, weight_kinks, smooth_joints and rebuilt in solidcore/src/sweep/loft_sections/runs.rs.

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private const double LoftDerivativeTolerance = 1e-6;
    private const double LoftControlGap = 1e-6;

    private static void MatchTangentLoftJoints(List<PreparedLoftRun>[] sections, bool closed, CancellationToken token)
    {
        if (sections.Length < 2)
            return;
        var pairs = ReadLoftRunJoints(sections[0], closed);
        if (closed && sections.Skip(1).Any(section => !pairs.SequenceEqual(ReadLoftRunJoints(section, closed))))
            return;

        var spans = Array.ConvertAll(sections, section => section.Select(run => run.Curve.GetBezierSpans()).ToArray());
        var joints = Array.ConvertAll(pairs, pair => ReadTangentLoftJoint(sections, spans, pair));
        var count = sections[0].Count;
        var kinks = new HashSet<int>[count][];
        for (var run = 0; run < count; run++)
        {
            token.ThrowIfCancellationRequested();
            kinks[run] = ReadLoftWeightKinks(Array.ConvertAll(spans, section => section[run]));
        }
        for (var attempt = 0; attempt <= count; attempt++)
        {
            token.ThrowIfCancellationRequested();
            var rebuilt = Array.ConvertAll(sections, section => section.ToArray());
            var refused = -1;
            for (var run = 0; run < count; run++)
            {
                token.ThrowIfCancellationRequested();
                var column = Array.ConvertAll(spans, section => section[run]);
                var start = joints.FirstOrDefault(joint => joint.Right == run);
                var end = joints.FirstOrDefault(joint => joint.Left == run);
                try
                {
                    if (TryRebuildLoftColumn(rebuilt, column, run, start, end, kinks[run], token))
                        continue;
                }
                catch (ArithmeticException)
                {
                    // A parameter map or its spline form exhausted the available precision.
                }
                refused = run;
                break;
            }
            if (refused < 0)
            {
                for (var i = 0; i < sections.Length; i++)
                for (var j = 0; j < count; j++)
                    sections[i][j] = rebuilt[i][j];
                return;
            }
            for (var i = 0; i < joints.Length; i++)
                if (joints[i] is { } joint && (joint.Left == refused || joint.Right == refused))
                    joints[i] = joint with { Slopes = null };
            foreach (var kink in kinks[refused])
                kink.Clear();
        }
    }

    private static (int Left, int Right)[] ReadLoftRunJoints(List<PreparedLoftRun> runs, bool closed)
    {
        var pairs = new List<(int Left, int Right)>();
        var first = 0;
        for (var i = 1; i < runs.Count; i++)
        {
            if (closed && !LoftRunEndpointsMeet(runs[i - 1].Curve, runs[i].Curve))
            {
                pairs.Add((i - 1, first));
                first = i;
            }
            else
                pairs.Add((i - 1, i));
        }
        if (closed)
            pairs.Add((runs.Count - 1, first));
        return [.. pairs];
    }

    private static bool LoftRunEndpointsMeet(BSplineCurve before, BSplineCurve after)
    {
        var start = after.ControlPoints[0];
        return before.ControlPoints[^1].OffsetFrom(start).Length <= 1e-9 * (1 + start.OffsetFrom(default).Length);
    }

    private static TangentLoftJoint ReadTangentLoftJoint(List<PreparedLoftRun>[] sections, BSplineCurve[][][] spans,
        (int Left, int Right) pair)
    {
        var (left, right) = pair;
        var free = new TangentLoftJoint(left, right, IsTangent: false, null);
        var ratios = new double[sections.Length];
        var jumps = new double[sections.Length];
        for (var i = 0; i < sections.Length; i++)
        {
            var a = sections[i][left].Curve;
            var b = sections[i][right].Curve;
            if (!LoftRunEndpointsMeet(a, b))
                return free;
            var incoming = a.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative;
            var outgoing = b.EvaluateWithDerivative(0, SplineKnotSide.Right).Derivative;
            if (!AreLoftTangentsAligned(incoming, outgoing))
                return free;
            var ratio = outgoing.Length / incoming.Length;
            var jump = ReadLoftWeightRate(spans[i][right][0], atEnd: false) -
                ratio * ReadLoftWeightRate(spans[i][left][^1], atEnd: true);
            if (!(ratio > 0 && double.IsFinite(ratio) && double.IsFinite(jump)))
                return free;
            ratios[i] = ratio;
            jumps[i] = jump;
        }
        var kept = free with { IsTangent = true };
        var mean = Math.Exp(ratios.Average(Math.Log));
        var jumpMean = jumps.Average();
        if (ratios.All(ratio => Math.Abs(mean / ratio - 1) <= LoftDerivativeTolerance) &&
            jumps.All(jump => Math.Abs(jump - jumpMean) <= LoftDerivativeTolerance))
            return kept;
        var target = mean;
        if (sections.All(section => section[right].Curve.Degree == 1))
            target = ratios.Max();
        else if (sections.All(section => section[left].Curve.Degree == 1))
            target = ratios.Min();
        return kept with { Slopes = Array.ConvertAll(ratios, ratio =>
        {
            var multiplier = target / ratio;
            return (Math.Min(1, 1 / multiplier), Math.Min(1, multiplier));
        }) };
    }

    private static HashSet<int>[] ReadLoftWeightKinks(BSplineCurve[][] column)
    {
        var observed = Array.ConvertAll(column, spans =>
        {
            var joints = new List<(int Index, double U, double Jump)>();
            for (var i = 1; i < spans.Length; i++)
            {
                var before = ReadLoftWeightRate(spans[i - 1], atEnd: true);
                var after = ReadLoftWeightRate(spans[i], atEnd: false);
                var jump = after - before;
                if (double.IsFinite(jump) && Math.Abs(jump) > LoftDerivativeTolerance * Math.Max(1, Math.Max(Math.Abs(before), Math.Abs(after))))
                    joints.Add((i, spans[i].DomainStart, jump));
            }
            return joints;
        });
        return Array.ConvertAll(observed, joints => joints
            .Where(joint => !observed.All(section => section.Any(other =>
                Math.Abs(joint.U - other.U) <= LoftDerivativeTolerance &&
                Math.Abs(joint.Jump - other.Jump) <= LoftDerivativeTolerance * Math.Max(1, Math.Abs(joint.Jump)))))
            .Select(joint => joint.Index).ToHashSet());
    }

    private static double ReadLoftWeightRate(BSplineCurve span, bool atEnd)
    {
        var weights = span.Weights;
        if (weights.IsEmpty)
            return 0;
        var relative = atEnd ? (weights[^1] - weights[^2]) / weights[^1] : (weights[1] - weights[0]) / weights[0];
        return (span.Degree * relative) / (span.DomainEnd - span.DomainStart);
    }

    private static bool TryRebuildLoftColumn(PreparedLoftRun[][] result, BSplineCurve[][] column, int run,
        TangentLoftJoint? start, TangentLoftJoint? end, HashSet<int>[] kinks, CancellationToken token)
    {
        var startSlopes = start?.Slopes;
        var endSlopes = end?.Slopes;
        if (column.All(spans => spans.All(span => span.Weights.IsEmpty || !span.Weights.ContainsAnyExcept(1d))))
        {
            if (startSlopes is not null && startSlopes.All(pair => pair.Start == 1))
                startSlopes = null;
            if (endSlopes is not null && endSlopes.All(pair => pair.End == 1))
                endSlopes = null;
        }
        if (startSlopes is null && endSlopes is null && kinks.All(points => points.Count == 0))
            return true;
        var startCut = .5 * column.Min(spans => spans[0].DomainEnd);
        var endCut = 1 - .5 * column.Min(spans => 1 - spans[^1].DomainStart);
        Span<double> breaks = stackalloc double[2];
        for (var row = 0; row < column.Length; row++)
        {
            token.ThrowIfCancellationRequested();
            var spans = column[row];
            var p = spans[0].Degree;
            if (p > 8)
                return false;
            var segments = new List<BSplineJoinSegment>();
            for (var i = 0; i < spans.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var span = spans[i];
                BSplineCurve.LoftSpanEnd? a = kinks[row].Contains(i) ? new(1, true) : null;
                BSplineCurve.LoftSpanEnd? b = kinks[row].Contains(i + 1) ? new(1, true) : null;
                var cuts = 0;
                var width = span.DomainEnd - span.DomainStart;
                if (i == 0 && startSlopes is not null)
                {
                    a = new(startSlopes[row].Start, true);
                    breaks[cuts++] = (startCut - span.DomainStart) / width;
                }
                if (i == spans.Length - 1 && endSlopes is not null)
                {
                    b = new(endSlopes[row].End, true);
                    var cut = (endCut - span.DomainStart) / width;
                    if (cuts == 0 || cut != breaks[cuts - 1])
                        breaks[cuts++] = cut;
                }
                if (a is null && b is null)
                {
                    segments.Add(new(span.ElevateDegree(2 * p)));
                    continue;
                }
                if (spans.Length == 1 && (a.HasValue && !b.HasValue && end?.IsTangent != true ||
                                         b.HasValue && !a.HasValue && start?.IsTangent != true))
                    cuts = 0;
                else if (cuts == 0)
                    breaks[cuts++] = .5;
                if (span.RecomposeLoftSpan(breaks[..cuts], a, b) is not { } pieces)
                    return false;
                foreach (var piece in pieces)
                {
                    var controls = piece.ControlPoints;
                    for (var j = 1; j < controls.Length; j++)
                        if (controls[j].OffsetFrom(controls[j - 1]).Length < LoftControlGap)
                            return false;
                    segments.Add(new(piece));
                }
            }
            if (BSplineCurve.Join(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(segments)) is not { } reparameterized)
                return false;
            result[row][run] = result[row][run] with { Curve = reparameterized, UnchangedPiece = null, RequiresCommonBasis = true };
        }
        return true;
    }

    private sealed record TangentLoftJoint(int Left, int Right, bool IsTangent, (double End, double Start)[]? Slopes);
}
