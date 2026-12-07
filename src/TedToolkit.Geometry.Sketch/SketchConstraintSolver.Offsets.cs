// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source and attachment solve in SolidCraft's crates/sketch/src/offset.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Solves an analytic sketch with one-way segment, circle and arc offset associations.</summary>
    /// <param name="request">The candidate positions, curve bindings and driving constraints. Use the last accepted pose as the start for unchanged geometry.</param>
    /// <param name="offsets">The bound outputs and their current signed driving distances.</param>
    /// <param name="previous">The optional earlier successful result for the same bindings, used for orientation checks and rollback.</param>
    /// <param name="cancellationToken">The token to observe during solving and offset reconstruction.</param>
    /// <returns>The accepted geometry or the pose before the attempted edit, with failure diagnostics.</returns>
    /// <remarks>
    /// Offsets are rebuilt from the solved sources before attachments are solved. A source-output parallel relation is implicit.
    /// With a previous result, attachments can follow a bounded continuation when a direct rebuild changes their branch.
    /// Curve bindings keep their addresses through distance or source changes. Derived circle radii and private endpoints
    /// can be determined even when the source center or other source coordinates can still move.
    /// </remarks>
    /// <exception cref="ArgumentException">The previous result is incompatible, an output or endpoint has multiple drivers, or offsets have a cyclic dependency.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A request operand, offset address, or distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d SolveWithOffsets(SketchSolveRequest2d request, ReadOnlySpan<SketchOffset2d> offsets,
        SketchSolveResult2d? previous = null, CancellationToken cancellationToken = default) =>
        SolveWithOffsetChains(request, [], offsets, previous, cancellationToken);

    /// <summary>Solves analytic offset chains, including their joins and existing round corners.</summary>
    /// <param name="request">The initial geometry, curve bindings, and candidate driving constraints.</param>
    /// <param name="chains">The bound open or closed segment and arc chains to rebuild.</param>
    /// <param name="offsets">Additional independently bound segment, circle, or arc offsets.</param>
    /// <param name="previous">The optional earlier solution for the same bindings, used for orientation checks and rollback.</param>
    /// <param name="cancellationToken">The token to observe while rebuilding and solving.</param>
    /// <returns>The accepted geometry, or a failed result retaining the previous geometry.</returns>
    /// <exception cref="ArgumentException">Bindings, ownership, or dependencies are inconsistent.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A chain, distance, constraint or operand is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d SolveWithOffsetChains(SketchSolveRequest2d request, ReadOnlySpan<SketchOffsetChain2d> chains,
        ReadOnlySpan<SketchOffset2d> offsets = default, SketchSolveResult2d? previous = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (previous is not null)
            ValidateEditBindings(request, previous);
        if (offsets.IsEmpty && chains.IsEmpty)
        {
            var ordinary = Solve(request, cancellationToken);
            return previous is not null && !ordinary.Succeeded ? RejectPointMotion(previous, ordinary, []) : ordinary;
        }

        ValidateConstraintOrder(request, cancellationToken);
        var geometry = new OffsetGeometry(request, offsets, chains, cancellationToken);
        var source = new OffsetConstraints(request, geometry, sourceOnly: true, cancellationToken);
        var complete = new OffsetConstraints(request, geometry, sourceOnly: false, cancellationToken);
        var supplied = source.At(request.Points, request.Segments, request.Circles, request.Arcs, request.Ellipses);
        var seed = SolveCore(supplied, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            analyzeRedundancy: false, offsetHolds: geometry.OutputHolds, distanceDirections: source.ToStage(previous?.DistanceDirections))!;
        if (!seed.Succeeded)
            return Rejected(request, previous, source.Original(seed.FailingConstraints), seed.ExceededSolveBudget);

        var rebuiltPoints = seed.Points.ToArray();
        var rebuiltCircles = seed.Circles.ToArray();
        if (geometry.Refresh(rebuiltPoints, seed.Segments.AsSpan(), rebuiltCircles, seed.Arcs.AsSpan(), cancellationToken) is { } failing)
            return Rejected(request, previous, [], false, failingOffsets: [failing]);

        var priorDirections = complete.ToStage(previous?.DistanceDirections);
        EditBranches? branches = null;
        if (previous is not null)
        {
            var stored = complete.At(previous.Points.AsSpan(), previous.Segments.AsSpan(), previous.Circles.AsSpan(),
                previous.Arcs.AsSpan(), previous.Ellipses.AsSpan());
            branches = CaptureEditBranches(stored, previous, cancellationToken);
            var fixedPoints = ReadFixedPoints(previous, geometry.CompleteHolds);
            var given = GetGivenLinkPoints(stored, fixedPoints, cancellationToken);
            CaptureLinkCorners(stored.PointConstraints, previous, given, branches, cancellationToken);
            priorDirections = CaptureDistanceDirections(branches.Distances, previous, priorDirections);
        }

        var held = SolveAttachments(rebuiltPoints, rebuiltCircles, seed.Ellipses.AsSpan());
        var heldFolds = held.Succeeded && branches is not null ? FindFoldedBranches(branches, priorDirections!, held) : [];
        var continuationSteps = 0;
        if ((!held.Succeeded || !heldFolds.IsEmpty) && previous is not null &&
            ContinueOffsetAttachments(request, geometry, previous, rebuiltPoints, rebuiltCircles, cancellationToken,
                out var walkedSteps) is { } walked)
        {
            var continued = SolveAttachments(walked.Points.AsSpan(), walked.Circles.AsSpan(), seed.Ellipses.AsSpan());
            if (continued.Succeeded && FindFoldedBranches(branches!, priorDirections!, continued).IsEmpty)
            {
                held = continued;
                heldFolds = [];
                continuationSteps = walkedSteps;
            }
        }
        if (!held.Succeeded)
            return Rejected(request, previous, complete.Original(held.FailingConstraints), held.ExceededSolveBudget);
        if (!heldFolds.IsEmpty)
        {
            var original = complete.Original(heldFolds);
            return Rejected(request, previous, original, false, folded: original);
        }

        var heldRequest = complete.At(held.Points.AsSpan(), held.Segments.AsSpan(), held.Circles.AsSpan(), held.Arcs.AsSpan(),
            held.Ellipses.AsSpan());
        var accepted = SolveCore(heldRequest, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            distanceDirections: priorDirections, offsetHolds: geometry.OutputHolds)!;
        if (!accepted.Succeeded)
            return Rejected(request, previous, complete.Original(accepted.FailingConstraints), accepted.ExceededSolveBudget);

        var folds = branches is null ? [] : FindFoldedBranches(branches, priorDirections!, accepted);
        if (!folds.IsEmpty)
        {
            var original = complete.Original(folds);
            return Rejected(request, previous, original, false, folded: original);
        }

        var regeneratedPoints = accepted.Points.ToArray();
        var regeneratedCircles = accepted.Circles.ToArray();
        var drift = geometry.Refresh(regeneratedPoints, accepted.Segments.AsSpan(), regeneratedCircles,
            accepted.Arcs.AsSpan(), cancellationToken) ?? geometry.FindDrift(accepted, regeneratedPoints, regeneratedCircles);
        if (drift is { } changed)
            return Rejected(request, previous, [], false, failingOffsets: [changed]);

        branches ??= CaptureEditBranches(heldRequest, held, cancellationToken);
        return new(accepted.Points, accepted.Segments, accepted.DegreesOfFreedom, accepted.Circles, accepted.Arcs,
            pointDetermined: accepted.PointDetermined, radiusDetermined: accepted.RadiusDetermined,
            redundantConstraints: complete.Original(accepted.RedundantConstraints),
            distanceDirections: complete.ToOriginal(CaptureDistanceDirections(branches.Distances, accepted, priorDirections)),
            conics: accepted.Conics, ellipses: accepted.Ellipses, ellipseRadiusDetermined: accepted.EllipseRadiusDetermined,
            controlSplines: accepted.ControlSplines, fitSplines: accepted.FitSplines, offsetContinuationSteps: continuationSteps);

        SketchSolveResult2d SolveAttachments(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<SketchCircle2d> circles,
            ReadOnlySpan<SketchEllipse2d> ellipses) =>
            SolveCore(complete.At(points, seed.Segments.AsSpan(), circles, seed.Arcs.AsSpan(), ellipses),
                nameof(SketchSolveRequest2d.PointConstraints), cancellationToken, distanceDirections: priorDirections,
                analyzeRedundancy: false, offsetHolds: geometry.CompleteHolds)!;
    }

    private static SketchSolveResult2d Rejected(SketchSolveRequest2d request, SketchSolveResult2d? previous,
        ImmutableArray<SketchConstraintRef2d> constraints, bool exceededBudget,
        ImmutableArray<SketchConstraintRef2d> folded = default, ImmutableArray<SketchCurveRef2d> failingOffsets = default) =>
        new(previous?.Points ?? ImmutableArray.Create(request.Points), previous?.Segments ?? ImmutableArray.Create(request.Segments), null,
            previous?.Circles ?? ImmutableArray.Create(request.Circles), previous?.Arcs ?? ImmutableArray.Create(request.Arcs),
            constraints, exceededBudget, foldedConstraints: folded, failingOffsets: failingOffsets,
            conics: previous?.Conics ?? ImmutableArray.Create(request.Conics),
            ellipses: previous?.Ellipses ?? ImmutableArray.Create(request.Ellipses),
            controlSplines: previous?.ControlSplines ?? ImmutableArray.Create(request.ControlSplines),
            fitSplines: previous?.FitSplines ?? ImmutableArray.Create(request.FitSplines));
}
