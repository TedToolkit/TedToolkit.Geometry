// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the classify, recover and insert sequence in blend/fillet_solver/p5 and blend/fillet_executive.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryInsertDetectedTangentRollover(BrepEdgeId edge, double radius, TangentRolloverBatchRoute route,
        bool hasPriorBatchRound, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body,
        [NotNullWhen(true)] out TangentRolloverPlacement? placement)
    {
        const double tangencyTolerance = BatchRolloverTangency;
        body = null;
        placement = null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!TryReadRollingBallGuide(edge, radius, radius, out var guide))
                return false;
            var offsets = guide.Offsets;
            var decided = route.Sampled
                ? TrySelectSampledTangentRollover(offsets, out var selection, tangencyTolerance, tolerance, cancellationToken)
                : TrySelectWholeTangentRollover(offsets, out selection, tangencyTolerance, cancellationToken);
            if (decided && (selection.First.HasValue || selection.Second.HasValue))
            {
                if (TryInsertWholeTangentRollover(offsets, selection, tolerance, tangencyTolerance, route.Sampled,
                        cancellationToken, out body, out placement))
                    return true;
                if (route.Sampled)
                    return false;
            }
            else if (IsCylinderRulingRound(offsets, tolerance) &&
                     TryInsertWholeTangentRollover(offsets, default, tolerance, tangencyTolerance, checkClearance: false,
                         cancellationToken, out body, out placement, continueCylinderCap: true))
            {
                return true;
            }
            // A prior round can leave a curved trim on an otherwise valid planar cap.
            else if ((route.CheckedBand || hasPriorBatchRound) &&
                     TryInsertWholeTangentRollover(offsets, default, tolerance, tangencyTolerance, checkClearance: false,
                         cancellationToken, out body, out placement))
            {
                return true;
            }
            if (!TryReadRolloverEdgeConvexity(edge, stepOff: false, cancellationToken, out var convex) ||
                !TryTraceEdgeOffsetSpine(guide, out var spine, tolerance) ||
                !spine.TryCreateCircularRoundSurface(out var round) ||
                !round.TryCreateSplineForm(tolerance, out var form))
                return false;
            var blend = form.NurbsForm;
            var first = ReadRail(spine.FirstFace, blend, first: true);
            var second = ReadRail(spine.SecondFace, blend, first: false);
            if (!TryAnalyzeBlendRollover(first, second, meetsAtClosedCorner: false, out var analysis, tolerance, cancellationToken) ||
                !IsOneTransition(analysis, out var reverse))
                return false;
            if (reverse)
            {
                blend = blend.ReverseU();
                first = ReadRail(spine.FirstFace, blend, first: true);
                second = ReadRail(spine.SecondFace, blend, first: false);
                if (!TryAnalyzeBlendRollover(first, second, meetsAtClosedCorner: false, out analysis, tolerance, cancellationToken) ||
                    !IsOneTransition(analysis, out var remainsReversed) || remainsReversed)
                    return false;
            }

            var u = blend.ActiveSurfaceBounds.U;
            var v = blend.ActiveSurfaceBounds.V;
            var a = new BlendRolloverSideSearch(first, analysis.First, ReadBlendTrim(u, v.Min));
            var b = new BlendRolloverSideSearch(second, analysis.Second, ReadBlendTrim(u, v.Max));
            if (!TryGetBlendRolloverStep(blend, a, b, (offsets.FirstOffset, offsets.SecondOffset),
                    convex, default, out var step, tangencyTolerance, cancellationToken) ||
                step.Next.Corner.HasValue ||
                !IsTangentChoice(step.First) && !IsTangentChoice(step.Second))
                return false;
            if (!TrySolveBlendRolloverStepCrossings(step, first, second, offsets.FirstOffset, offsets.SecondOffset,
                    out var solved, tolerance, cancellationToken) || solved.First.HasValue == solved.Second.HasValue)
                return false;
            return TryInsertTangentBlendRollover(step, offsets,
                solved.First ?? solved.Second!.Value, reverse, tolerance, tangencyTolerance, cancellationToken, out body, out placement);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        static BlendRolloverRail ReadRail(BrepFaceId face, BSplineSurface surface, bool first) =>
            new(face, surface.CreateIsoCurveAtV(first ? surface.DomainV.Start : surface.DomainV.End));

        static BSplineCurve ReadBlendTrim(ParameterInterval interval, double v) =>
            new LineSegment3d(new(interval.Min, v, 0), new(interval.Max, v, 0)).ToBSplineCurve(interval);

        static bool IsTangentChoice(BlendRolloverSideChoice side) => side.Edge.HasValue && side.IsTangent && !side.TrimSideFaces;
    }

    private static bool IsOneTransition(BlendRolloverAnalysis analysis, out bool reverse)
    {
        reverse = false;
        if (analysis.Kind != BlendRolloverKind.Segmented)
            return false;
        var a = analysis.First.Intervals;
        var b = analysis.Second.Intervals;
        if (a.Length == 1)
            (a, b) = (b, a);
        if (a.Length != 2 || b.Length != 1 || Outside(b[0]) ||
            Outside(a[0]) == Outside(a[1]))
            return false;
        reverse = Outside(a[0]);
        return true;

        static bool Outside(BrepFaceCurveInterval part) => part.Midpoint.Classification.Location == BrepFacePointLocation.Outside;
    }
}
