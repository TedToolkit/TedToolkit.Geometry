// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the offset substitution and retrace in fillet_solver/p5/recovery.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A retraced piece of a round with its new supports and original guide parameters.</summary>
/// <param name="Seam">The shared section contacts in the new support charts, in guide support order.</param>
/// <param name="FirstOffset">The signed distance on the first support in <paramref name="Seam"/>.</param>
/// <param name="SecondOffset">The signed distance on the second support in <paramref name="Seam"/>.</param>
/// <param name="StartGuideParameter">The seam station on the original guide.</param>
/// <param name="EndGuideParameter">The end station on the original guide.</param>
/// <param name="Rails">The rebuilt centerline, rails, and support parameter curves, from seam to end.</param>
public sealed record BrepTangentRolloverPiece(BrepBlendSectionContacts Seam, double FirstOffset,
    double SecondOffset, double StartGuideParameter, double EndGuideParameter, RebuiltRoundRails Rails);

public sealed partial class Brep
{
    /// <summary>Switches one rail to the support across a tangent edge and retraces both rolling-ball rails.</summary>
    /// <param name="step">The scheduled selection containing the tangent edge.</param>
    /// <param name="offsets">The original guide and the signed offsets of equal magnitude on its two supports.</param>
    /// <param name="crossing">The paired constant-offset crossing solved on the original supports.</param>
    /// <param name="endGuideParameter">A stop on the original guide, before another support change.</param>
    /// <param name="piece">The retraced piece on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for the join and fits.</param>
    /// <param name="tangencyToleranceRadians">The angular tangency tolerance in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels support checks and retracing.</param>
    /// <returns>True if the seam transports to the adjacent chart and both rebuilt rails remain on their supports.</returns>
    /// <remarks>The offset sign changes when the two natural normals oppose. The shared center and two contact
    /// points are preserved at the seam. The guide can be traversed in either direction. This operation produces
    /// the post-seam geometry for insertion at a single support change.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, tolerance, offset, or guide parameter is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRetraceTangentBlendRollover(BlendRolloverStep step, BrepBlendEdgeOffsets offsets,
        BrepBlendRailCrossing crossing, double endGuideParameter, [NotNullWhen(true)] out BrepTangentRolloverPiece? piece,
        double tolerance = 1e-6, double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        ValidateRailCrossingOffsets(offsets.FirstOffset, offsets.SecondOffset, tolerance);
        ValidateSectorAngle(tangencyToleranceRadians);
        var guide = RequireEdgeForQuery(offsets.Edge);
        _ = RequireFaceForQuery(offsets.FirstFace);
        _ = RequireFaceForQuery(offsets.SecondFace);
        if (!double.IsFinite(endGuideParameter) || !guide.Interval.Contains(endGuideParameter))
            throw new ArgumentOutOfRangeException(nameof(endGuideParameter));
        cancellationToken.ThrowIfCancellationRequested();
        piece = null;
        var (originalFace, trim, side) = RequireFaceEdgeUse(crossing.Side);
        var firstChanges = crossing.Side.Face == offsets.FirstFace;
        var old = crossing.Side.Face;
        var other = firstChanges ? offsets.SecondFace : offsets.FirstFace;
        var choice = firstChanges ? step.First : step.Second;
        var seam = crossing.Contacts;
        if (offsets.FirstOffset == 0 || offsets.SecondOffset == 0 ||
            Math.Abs(Math.Abs(offsets.FirstOffset) - Math.Abs(offsets.SecondOffset)) > tolerance ||
            !firstChanges && old != offsets.SecondFace || old == other || !choice.IsTangent || choice.TrimSideFaces ||
            trim.Edge is not { } sideId || choice.Edge != sideId || sideId == offsets.Edge ||
            !side.Interval.Contains(crossing.EdgeParameter) || seam.First.Face != old || seam.Second.Face != other ||
            !seam.OffsetCenter.IsFinite || !seam.First.Point.IsFinite || !seam.Second.Point.IsFinite ||
            originalFace.ProceduralBlend is not null)
            return false;

        var originalUses = GetRadialEdgeUses(offsets.Edge);
        if (originalUses.Length != 2 ||
            !((originalUses[0].Face == old && originalUses[1].Face == other) ||
              (originalUses[1].Face == old && originalUses[0].Face == other)))
            return false;
        var radial = GetRadialEdgeUses(sideId);
        var index = radial.IndexOf(crossing.Side);
        if (radial.Length != 2 || index < 0 || radial[1 - index].Face == old || radial[1 - index].Face == other)
            return false;

        try
        {
            var beyond = radial[1 - index];
            var destination = GetFace(beyond.Face);
            var accuracy = tolerance + side.Tolerance;
            if (!double.IsFinite(accuracy) || destination.ProceduralBlend is not null ||
                !TryGetRolloverCrossingTangency(sideId, seam.First.Point, tangencyToleranceRadians, out var judgement, out _) ||
                !judgement.IsTangent ||
                !TryGetEdgeUseBinormal(beyond, crossing.EdgeParameter, new(beyond.Face, false),
                    out var frame, projectWhenTrimMissing: true) ||
                frame.Point.OffsetFrom(seam.First.Point).Length > accuracy)
                return false;

            var oldOffset = firstChanges ? offsets.FirstOffset : offsets.SecondOffset;
            var newOffset = judgement.OppositeNormals ? -oldOffset : oldOffset;
            if (frame.Point.Along(frame.FaceNormal, newOffset).OffsetFrom(seam.OffsetCenter).Length > accuracy ||
                destination.Surface.CheckOffsetRegularity(newOffset, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular)
                return false;
            var updated = new BrepBlendSectionContact(beyond.Face, frame.SurfaceParameters, frame.Point);
            seam = firstChanges ? new(seam.OffsetCenter, updated, seam.Second) : new(seam.OffsetCenter, seam.Second, updated);
            var firstOffset = firstChanges ? newOffset : offsets.FirstOffset;
            var secondOffset = firstChanges ? offsets.SecondOffset : newOffset;
            if (ClosestPointOnEdge(offsets.Edge, seam.OffsetCenter, tolerance)?.EdgeParameter is not { } start ||
                start == endGuideParameter ||
                !TryBuildTangentRolloverRails(guide, start, endGuideParameter, seam, firstOffset, secondOffset,
                    firstChanges, !firstChanges, accuracy, tolerance, cancellationToken, out var rails))
                return false;
            piece = new(seam, firstOffset, secondOffset, start, endGuideParameter, rails);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

    }

    private bool TryBuildTangentRolloverRails(BrepEdge guide, double from, double to, BrepBlendSectionContacts seam,
        double firstOffset, double secondOffset, bool firstInterior, bool secondInterior, double accuracy, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out RebuiltRoundRails? rails)
    {
        rails = null;
        var a = GetFace(seam.First.Face);
        var b = GetFace(seam.Second.Face);
        var first = ReadRailCrossingSupport(a, firstOffset) with { Seed = seam.First.Parameters };
        var second = ReadRailCrossingSupport(b, secondOffset) with { Seed = seam.Second.Parameters };
        if (!TryReadTangentRolloverStations(guide, from, to, seam, first, second, accuracy,
                tolerance, cancellationToken, out var plan, out var witnesses) ||
            !ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, first, ReadRolloverChart(a.Surface),
                second, ReadRolloverChart(b.Surface), tolerance, out var rebuilt, cancellationToken) ||
            !ContainsRebuiltRail(seam.First.Face, rebuilt.FirstParameters, firstInterior) ||
            !ContainsRebuiltRail(seam.Second.Face, rebuilt.SecondParameters, secondInterior))
            return false;
        rails = rebuilt;
        return true;

        bool ContainsRebuiltRail(BrepFaceId face, BSplineCurve2d uv, bool requireInterior)
        {
            var surface = GetFace(face).Surface;
            var pcurve = uv.EmbeddedCurve.ToFiniteCartesianSpline();
            var trace = new CurveOnSurface(surface, pcurve, surface.ActiveSurfaceBounds,
                continueEndSpans: false, useStoredUv: true);
            var intervals = ClassifyFaceCurve(face, trace, accuracy, cancellationToken).Intervals;
            var hasInterior = false;
            foreach (var part in intervals)
            {
                if (!OnFace(part.Start) || !OnFace(part.End) || !OnFace(part.Midpoint))
                    return false;
                hasInterior |= part.Midpoint.Classification.Location == BrepFacePointLocation.Interior;
            }
            return !intervals.IsEmpty && (!requireInterior || hasInterior);
        }

        static bool OnFace(BrepFaceCurveStation station) => station.Classification.Location is BrepFacePointLocation.Interior
            or BrepFacePointLocation.Edge or BrepFacePointLocation.Vertex;
    }

    private static bool TryReadTangentRolloverStations(BrepEdge guide, double start, double end, BrepBlendSectionContacts seam,
        RoundStationSupport a, RoundStationSupport b, double seamTolerance, double tolerance, CancellationToken cancellationToken,
        out RoundRailStationPlan plan, out RoundSectionWitness[] witnesses)
    {
        const int spans = 8;
        var order = new RoundRailStation[spans + 1];
        plan = new(order, guideIsClosed: false, crossesSeam: false);
        witnesses = new RoundSectionWitness[order.Length];
        var sign = Math.Sign(end - start);
        var solveTolerance = Math.Max(double.Epsilon, tolerance / 32);
        for (var i = 0; i <= spans; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = double.Lerp(start, end, (double)i / spans);
            var side = t == guide.Interval.Max || t != guide.Interval.Min && (i == spans ? sign > 0 : sign < 0)
                ? SplineKnotSide.Left : SplineKnotSide.Right;
            var guideJet = guide.Curve.EvaluateJet(t, side);
            guideJet = guideJet with { FirstDerivative = guideJet.FirstDerivative.Scale(sign) };
            if (!ExactRoundBuilder.TrySolveSpineStation(a, b, guideJet, solveTolerance, includeAcceleration: false,
                    out var solved, out _, out _, out _) ||
                i == 0 && (solved.Center.OffsetFrom(seam.OffsetCenter).Length > seamTolerance ||
                    solved.FirstContact.OffsetFrom(seam.First.Point).Length > seamTolerance ||
                    solved.SecondContact.OffsetFrom(seam.Second.Point).Length > seamTolerance))
                return false;
            witnesses[i] = new(new(solved.Center, solved.FirstParameters, solved.SecondParameters), solved.Derivative);
            order[i] = new(i, t, false);
            a = a with { Seed = KeepSpineSeedNear(a.AnalyticExtension, solved.FirstParameters, a.Seed) };
            b = b with { Seed = KeepSpineSeedNear(b.AnalyticExtension, solved.SecondParameters, b.Seed) };
        }
        return true;
    }

    private static RoundSectionChart ReadRolloverChart(BSplineSurface surface)
    {
        var (u, v) = SplineClosure.GetClosedAxes(surface);
        return new(surface.ActiveSurfaceBounds, (u ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
            (v ? SurfaceSeamDirections.V : SurfaceSeamDirections.None));
    }
}
