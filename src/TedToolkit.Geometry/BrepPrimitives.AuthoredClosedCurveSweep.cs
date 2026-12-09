// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed Follow branch of solidcore-ops/src/sweep.rs::curve_swept.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static PlacedSweepResult? TryCreateAuthoredClosedCurveSweep(ReadOnlySpan<ICurve3d> profile,
        ReadOnlySpan<ICurve3d> path, double modelTolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        const double pathGap = 1e-9;
        var segments = SweepPathQueries.ReadClosedSegmented(path);
        if (profile.IsEmpty || segments.IsDefault)
            return null;

        var proofTolerance = Math.Min(pathGap, modelTolerance);
        foreach (var curve in profile)
            if (curve is not LineSegment3d { Start.IsFinite: true, End.IsFinite: true })
                return null;
        var runs = SweepPathQueries.GetClosedLoopRuns(profile, proofTolerance);
        var nested = runs.Length == 2
            ? ReadClosedNestedSweepSection(profile, path, segments.AsSpan(), modelTolerance, proofTolerance) : null;
        var splines = runs.Length == 1
            ? ReadClosedSweepSection(profile, path, segments.AsSpan(), modelTolerance, proofTolerance) : nested?.Splines;
        if (splines is null)
            return null;

        var firstCount = runs[0].GetOffsetAndLength(profile.Length).Length;
        var hasTail = nested.HasValue;
        // Nesting proves the supported geometry. The authored head still supplies the material body and its placements.
        var headIsOuter = nested is not { } ordered || ordered.Outer.Equals(runs[0]);
        if (ReadPathPieces<CircularArc3d>(path) is not { } arcs ||
            SweepPathQueries.ClassifyCircular(arcs).Verdict != ToleranceVerdict.Yes)
            CheckPlacedSweepCornerClearance(profile, segments.AsSpan());

        SweepPathPlacements? sampledHead = null;
        try
        {
            var trajectory = JoinPlacedSweepPath(path, modelTolerance);
            var head = TryFitAuthoredClosedTube(splines.AsSpan(0, firstCount), trajectory, modelTolerance, cancellationToken,
                out sampledHead);
            var tail = hasTail && head is not null
                ? TryFitAuthoredClosedTube(splines.AsSpan(firstCount), trajectory, modelTolerance, cancellationToken, out _) : null;
            var fitted = FinishAuthoredClosedTubes(head, tail, hasTail, headIsOuter, modelTolerance, cancellationToken, out var empty);
            if (fitted is not null || empty && !headIsOuter)
                return fitted;
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error) || error is InvalidOperationException)
        {
            // Use the same authored order in the independent exact-wall retry.
        }

        cancellationToken.ThrowIfCancellationRequested();
        // The segmented builder measures half arc length. Keep the original curve samples for the authored head.
        if (sampledHead is not { } placements)
            return null;
        try
        {
            var head = TryClosedSweepWalls(profile[runs[0]], segments.AsSpan(), modelTolerance, proofTolerance);
            cancellationToken.ThrowIfCancellationRequested();
            var tail = hasTail && head is not null
                ? TryClosedSweepWalls(profile[runs[1]], segments.AsSpan(), modelTolerance, proofTolerance) : null;
            cancellationToken.ThrowIfCancellationRequested();
            var exact = FinishAuthoredClosedTubes(head, tail, hasTail, headIsOuter, modelTolerance, cancellationToken, out _);
            return exact is null ? null : exact with { Placements = placements };
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error) || error is InvalidOperationException)
        {
            return null;
        }
    }

    private static PlacedSweepResult? TryFitAuthoredClosedTube(ReadOnlySpan<BSplineCurve> profile, BSplineCurve trajectory,
        double modelTolerance, CancellationToken cancellationToken, out SweepPathPlacements? sampled)
    {
        sampled = null;
        cancellationToken.ThrowIfCancellationRequested();
        Span<Transform3d> stations = stackalloc Transform3d[3];
        var options = new CurveSweepOptions(Tolerance: modelTolerance) { ProfileAtPathStart = true };
        var fitted = CreateCurveSweepCore(profile, trajectory, options, scale: null, stations, closedPath: true);
        var placements = new SweepPathPlacements(stations[0], stations[1], stations[2]);
        sampled = placements;
        return fitted.Body.IsManifoldSolid && fitted.Body.GetMaterialCensus() == (1, 0) &&
            fitted.Body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? new(fitted.Body, placements, SweepRoute.Curve) : null;
    }

    private static PlacedSweepResult? FinishAuthoredClosedTubes(PlacedSweepResult? head, PlacedSweepResult? tail,
        bool hasTail, bool headIsOuter, double tolerance, CancellationToken cancellationToken, out bool empty)
    {
        empty = false;
        if (head is null || !hasTail)
            return head;
        if (tail is null)
            return null;

        var body = Brep.Boolean(head.Body, tail.Body, BrepBooleanOperation.Difference, tolerance, cancellationToken);
        empty = body.Faces.IsEmpty;
        if (empty || !headIsOuter || body.Faces.Length != head.Body.Faces.Length + tail.Body.Faces.Length ||
            body.Edges.Length != head.Body.Edges.Length + tail.Body.Edges.Length ||
            body.Vertices.Length != head.Body.Vertices.Length + tail.Body.Vertices.Length ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 1) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        return new(body, head.Placements, head.Route);
    }
}
