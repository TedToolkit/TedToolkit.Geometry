using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Solves a planar sketch with the specified points temporarily held at new positions.</summary>
    /// <param name="request">The entities and driving constraints for the previous solution.</param>
    /// <param name="previous">A successful result for the same bindings and driving constraints.</param>
    /// <param name="targets">The required positions. Each point may appear at most once.</param>
    /// <param name="cancellationToken">The token to observe while solving.</param>
    /// <returns>The new solution, or a failed result with all of the previous geometry.</returns>
    /// <remarks>
    /// Fixed geometry and driving constraints still apply. The previous pose supplies the side used to seed
    /// intersections of supported line and circle loci. Placements can anchor further intersections.
    /// The reported degrees of freedom and determined flags describe the driving constraints after the holds are released.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">The previous solution is incompatible, or a point appears twice.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A point index, target position or request entry is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d SolveWithPointTargets(SketchSolveRequest2d request, SketchSolveResult2d previous,
        ReadOnlySpan<SketchPointTarget2d> targets, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        ValidateEditBindings(request, previous);
        if (targets.IsEmpty)
            return previous;

        var seen = new HashSet<int>();
        foreach (var target in targets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ValidatePointTarget(target, previous.Points.Length, nameof(targets));
            if (!seen.Add(target.Point))
                throw new ArgumentException("Each target must address a different point.", nameof(targets));
        }

        var pose = WithPose(request, previous);
        var branches = CaptureEditBranches(pose, previous, cancellationToken);
        var directions = CaptureDistanceDirections(branches.Distances, previous, previous.DistanceDirections);
        var seed = SeedTargetAnchors(pose, previous, targets, cancellationToken);
        var heldPose = seed is null ? pose : WithPose(request, seed, previous.Circles.AsSpan(),
            previous.Arcs.AsSpan(), previous.Ellipses.AsSpan());
        var held = SolveCore(heldPose, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            distanceDirections: directions, analyzeRedundancy: false, pointHolds: targets)!;
        if (seed is not null && !held.Succeeded)
            held = SolveCore(pose, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
                distanceDirections: directions, analyzeRedundancy: false, pointHolds: targets)!;
        if (!held.Succeeded)
            return RejectPointMotion(previous, held, []);

        var solved = SolveCore(WithPose(request, held), nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            distanceDirections: directions)!;
        if (!solved.Succeeded)
            return RejectPointMotion(previous, solved, []);

        var folded = FindFoldedBranches(branches, directions, solved);
        if (!folded.IsEmpty)
            return RejectPointMotion(previous, solved, folded);

        foreach (var target in targets)
            if (solved.Points[target.Point].Position.DistanceTo(target.Position) > ResidualTolerance)
                return RejectPointMotion(previous, solved, []);

        return RememberPointMotion(solved, branches, directions);
    }

    /// <summary>Moves one point toward a target along the freedoms of a solved planar sketch.</summary>
    /// <param name="request">The entities and driving constraints for the previous solution.</param>
    /// <param name="previous">A successful result for the same bindings and driving constraints.</param>
    /// <param name="target">The point and its desired position in sketch units.</param>
    /// <param name="maximumStep">The positive bound on the total displacement in one tangent step, before constraint correction.</param>
    /// <param name="cancellationToken">The token to observe while solving.</param>
    /// <returns>A feasible solution closer to the target, or the previous solution if no better pose is found.
    /// A failed solve returns the previous geometry with failure diagnostics.</returns>
    /// <remarks>
    /// An unreachable target can leave a nonzero distance to the returned point. A fixed or fully determined
    /// point can stay in place. The search discards trials that turn over a tracked solution branch.
    /// The iterations and existing per-component work limits bound the local search.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">The previous solution is incompatible.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The target point, position, step bound or request entry is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d MovePointTowards(SketchSolveRequest2d request, SketchSolveResult2d previous,
        SketchPointTarget2d target, double maximumStep, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        ValidateEditBindings(request, previous);
        ValidatePointTarget(target, previous.Points.Length, nameof(target));
        if (!double.IsFinite(maximumStep) || maximumStep <= 0)
            throw new ArgumentOutOfRangeException(nameof(maximumStep));

        var originalError = previous.Points[target.Point].Position.DistanceTo(target.Position);
        if (originalError <= ResidualTolerance || previous.PointDetermined[target.Point])
            return previous;

        var pose = WithPose(request, previous);
        var branches = CaptureEditBranches(pose, previous, cancellationToken);
        var directions = CaptureDistanceDirections(branches.Distances, previous, previous.DistanceDirections);
        var solved = SolveCore(pose, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            distanceDirections: directions, pointMotion: new(target, maximumStep, branches))!;
        if (!solved.Succeeded)
            return RejectPointMotion(previous, solved, []);

        if (solved.Points[target.Point].Position.DistanceTo(target.Position) >= originalError ||
            !FindFoldedBranches(branches, directions, solved).IsEmpty)
            return previous;

        return RememberPointMotion(solved, branches, directions);
    }

    private static void ValidatePointTarget(SketchPointTarget2d target, int pointCount, string parameter)
    {
        if ((uint)target.Point >= (uint)pointCount || !IsCoordinateValid(target.Position.X) ||
            !IsCoordinateValid(target.Position.Y))
            throw new ArgumentOutOfRangeException(parameter, "The point target must have a valid index and finite coordinates within ±10⁹.");
    }

    private static SketchSolveRequest2d WithPose(SketchSolveRequest2d request, SketchSolveResult2d pose) =>
        WithPose(request, pose.Points.AsSpan(), pose.Circles.AsSpan(), pose.Arcs.AsSpan(), pose.Ellipses.AsSpan());

    private static SketchSolveRequest2d WithPose(SketchSolveRequest2d request, ReadOnlySpan<SketchPoint2d> points,
        ReadOnlySpan<SketchCircle2d> circles, ReadOnlySpan<SketchArc2d> arcs, ReadOnlySpan<SketchEllipse2d> ellipses) =>
        new(points)
        {
            Segments = request.Segments,
            Circles = circles,
            Arcs = arcs,
            Conics = request.Conics,
            Ellipses = ellipses,
            EllipseRadii = request.EllipseRadii,
            ControlSplines = request.ControlSplines,
            FitSplines = request.FitSplines,
            PointConstraints = request.PointConstraints,
            SegmentConstraints = request.SegmentConstraints,
            SegmentRelations = request.SegmentRelations,
            CircleConstraints = request.CircleConstraints,
            ArcConstraints = request.ArcConstraints,
            PointCurveConstraints = request.PointCurveConstraints,
            CurvePairConstraints = request.CurvePairConstraints,
            PatternPoints = request.PatternPoints,
            ConstraintOrder = request.ConstraintOrder,
        };

    private static SketchSolveResult2d RejectPointMotion(SketchSolveResult2d previous, SketchSolveResult2d attempted,
        ImmutableArray<SketchConstraintRef2d> folded) =>
        new(previous.Points, previous.Segments, null, previous.Circles, previous.Arcs,
            attempted.FailingConstraints.Concat(folded).Distinct().OrderBy(address => address.Family)
                .ThenBy(address => address.Index).ToImmutableArray(), attempted.ExceededSolveBudget,
            foldedConstraints: folded, conics: previous.Conics, ellipses: previous.Ellipses, controlSplines: previous.ControlSplines,
            fitSplines: previous.FitSplines);

    private static SketchSolveResult2d RememberPointMotion(SketchSolveResult2d solved, EditBranches branches,
        ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions) =>
        new(solved.Points, solved.Segments, solved.DegreesOfFreedom, solved.Circles, solved.Arcs,
            pointDetermined: solved.PointDetermined, radiusDetermined: solved.RadiusDetermined,
            redundantConstraints: solved.RedundantConstraints,
            distanceDirections: CaptureDistanceDirections(branches.Distances, solved, directions), conics: solved.Conics,
            ellipses: solved.Ellipses, ellipseRadiusDetermined: solved.EllipseRadiusDetermined, controlSplines: solved.ControlSplines,
            fitSplines: solved.FitSplines);
}
