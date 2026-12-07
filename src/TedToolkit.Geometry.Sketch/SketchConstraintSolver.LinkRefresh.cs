// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continuation of moved fixed geometry in SolidCraft's sketch/src/solver.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Refreshes fixed planar geometry and re-solves the constraints that read it.</summary>
    /// <param name="request">The unchanged bindings and driving constraints of the stored solution.</param>
    /// <param name="previous">The successful solution before the linked sources moved.</param>
    /// <param name="points">Current point positions by stable index. Lost and frozen sources retain their positions.</param>
    /// <param name="radii">Current fixed circle radii by stable index. Lost and frozen sources retain their radii.</param>
    /// <param name="cancellationToken">The token to observe during refresh and continuation.</param>
    /// <returns>The new solution, or a failed result retaining all the previous geometry.</returns>
    /// <remarks>
    /// Resolve the sources before calling. Keep curve bindings and driving values the same. When both driving
    /// values and sources change, solve the dimension edit at the stored geometry first and pass its accepted result.
    /// Continuation may keep the previous side of a dimension even when a direct solve reaches its opposite side.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">An addressed operand is repeated, movable, or incompatible with the previous solution.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An address, source state, point, radius, or request operand is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d SolveAfterLinkRefresh(SketchSolveRequest2d request, SketchSolveResult2d previous,
        ReadOnlySpan<SketchLinkedPoint2d> points, ReadOnlySpan<SketchLinkedRadius2d> radii = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        ValidateEditBindings(request, previous);
        var workspace = new LinkRefreshWorkspace(previous, points, radii, cancellationToken);
        if (workspace.Span == 0)
            return previous;

        var branches = CaptureEditBranches(WithPose(request, previous), previous, cancellationToken);
        var given = GetGivenLinkPoints(request, workspace.FixedPoints, cancellationToken);
        CaptureLinkCorners(request.PointConstraints, previous, given, branches, cancellationToken);
        var senses = CaptureLinkSenses(request.SegmentRelations, previous.Segments, given);
        var directions = CaptureDistanceDirections(branches.Distances, previous, previous.DistanceDirections);
        var direct = workspace.Correct(request, previous, null, 1, 0, directions, true, cancellationToken);
        var directFolds = direct.Succeeded ? FindFoldedBranches(branches, directions, direct) : [];
        if (direct.Succeeded && directFolds.IsEmpty && KeepsLinkSenses(senses, previous, direct, 0))
            return Accept(direct, 0);

        if (WalkLinkGeometry(workspace, request, previous, branches, senses, directions, cancellationToken, out var steps) is { } walked)
            return Accept(walked, steps);

        // Parallel and perpendicular senses prefer continuation. A direct solution on
        // the correct side remains admissible when the source prevents a continuous walk.
        return direct.Succeeded && directFolds.IsEmpty ? Accept(direct, 0) : RejectPointMotion(previous, direct, directFolds);

        SketchSolveResult2d Accept(SketchSolveResult2d result, int steps) =>
            new(result.Points, result.Segments, result.DegreesOfFreedom, result.Circles, result.Arcs,
                pointDetermined: result.PointDetermined, radiusDetermined: result.RadiusDetermined,
                redundantConstraints: result.RedundantConstraints,
                distanceDirections: CaptureDistanceDirections(branches.Distances, result, directions), linkContinuationSteps: steps,
                conics: result.Conics, ellipses: result.Ellipses, ellipseRadiusDetermined: result.EllipseRadiusDetermined,
                controlSplines: result.ControlSplines, fitSplines: result.FitSplines);
    }

    private static SketchSolveResult2d? WalkLinkGeometry(LinkRefreshWorkspace workspace, SketchSolveRequest2d request,
        SketchSolveResult2d previous, EditBranches branches, List<LinkSense> senses,
        ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions, CancellationToken cancellationToken,
        out int intermediate, bool analyzeFinal = true)
    {
        const int Positions = 4096;
        const int MaximumAttempts = 400;
        intermediate = 0;
        var accepted = previous;
        SketchSolveResult2d? penultimate = null;
        var position = 0;
        var earlierPosition = 0;
        var step = 4;
        var limit = Positions;
        var run = 0;
        for (var attempt = 0; attempt < MaximumAttempts && step > 0; attempt++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = Math.Min(Positions, position + step);
            var scale = penultimate is not null ? (double)(next - position) / (position - earlierPosition) : 0;
            var reach = step == 1 ? 4 * workspace.Span / Positions : 0;
            var candidate = TryLinkStep(workspace, request, accepted, penultimate, (double)next / Positions,
                scale, directions, analyzeFinal && next == Positions, cancellationToken);
            if (candidate is not null && candidate.Succeeded &&
                FindFoldedBranches(branches, directions, candidate).IsEmpty && KeepsLinkSenses(senses, accepted, candidate, reach))
            {
                if (next == Positions)
                    return candidate;

                (penultimate, earlierPosition) = (accepted, position);
                (accepted, position) = (candidate, next);
                intermediate++;
                if (++run == 3)
                    (limit, run) = (Math.Min(Positions, 2 * limit), 0);
                step = Math.Min(limit, 2 * step);
            }
            else
            {
                step /= 2;
                (limit, run) = (step, 0);
            }
        }

        return null;
    }

    private static SketchSolveResult2d? TryLinkStep(LinkRefreshWorkspace workspace, SketchSolveRequest2d request,
        SketchSolveResult2d accepted, SketchSolveResult2d? penultimate, double fraction, double scale,
        ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions, bool analyzeRedundancy, CancellationToken cancellationToken)
    {
        try
        {
            return workspace.Correct(request, accepted, penultimate, fraction, scale, directions, analyzeRedundancy, cancellationToken);
        }
        catch (ArgumentOutOfRangeException error) when (error.ParamName is nameof(SketchSolveRequest2d.SegmentRelations)
            or nameof(SketchSolveRequest2d.PointCurveConstraints) or nameof(SketchSolveRequest2d.CurvePairConstraints))
        {
            // An intermediate reference can momentarily be too short or make a
            // slot dimension smaller than its cap geometry.
            return null;
        }
    }
}
