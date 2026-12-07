using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Applies driving dimension values to a solved planar sketch and solves again.</summary>
    /// <param name="request">The bindings and driving values for the previous solution.</param>
    /// <param name="previous">A successful result with the same bindings and dimension values.</param>
    /// <param name="edits">The new values, addressed in the request's constraint collections.</param>
    /// <param name="cancellationToken">The token to observe during every solve attempt.</param>
    /// <returns>The new solution, or a failed result with all geometry from <paramref name="previous"/>.</returns>
    /// <remarks>
    /// Use the accepted values in the request for a subsequent edit and carry forward the returned solution.
    /// The solution retains the last direction of point and segment distances so that a dimension can reopen through zero.
    /// A direct solve is tried first. The solver can then approach the new values through progressively sized substeps.
    /// Sparse correction attempts share a limit of 250,000 participating coordinates summed across trial steps.
    /// </remarks>
    /// <exception cref="ArgumentException">The previous solution is incompatible, or an edit does not address a unique driving dimension.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The request or a new dimension value is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d SolveAfterDimensionEdit(SketchSolveRequest2d request, SketchSolveResult2d previous,
        ReadOnlySpan<SketchDimensionEdit2d> edits, CancellationToken cancellationToken = default)
    {
        const int Substeps = 64;
        const int MaximumAttempts = 32;
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        ValidateEditBindings(request, previous);
        if (edits.IsEmpty)
            return previous;

        var workspace = new DimensionWorkspace(request);
        var changed = new List<DimensionChange>(edits.Length);
        var addresses = new HashSet<SketchConstraintRef2d>();
        foreach (var edit in edits)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ContainsConstraint(request, edit.Constraint) || !addresses.Add(edit.Constraint) ||
                !workspace.TryGetValue(edit.Constraint, out var value, out var interpolation))
                throw new ArgumentException("Each edit must address a unique driving dimension.", nameof(edits));

            if (!double.IsFinite(edit.Value) || !double.IsFinite(value))
                throw new ArgumentOutOfRangeException(nameof(edits), "A dimension value must be finite.");

            if (edit.Value != value)
                changed.Add(new(edit.Constraint, value, edit.Value, interpolation));
        }

        if (changed.Count == 0)
            return previous;

        var branches = CaptureEditBranches(workspace.CreateRequest(previous), previous, cancellationToken);
        var directions = CaptureDistanceDirections(branches.Distances, previous, previous.DistanceDirections);
        var sparseWork = new SparseEditWork();
        var direct = SolveStep(previous, Substeps);
        var folded = direct.Succeeded ? FindFoldedBranches(branches, directions, direct) : [];
        if (direct.Succeeded && folded.IsEmpty)
            return Accepted(direct, 0);

        if (direct.ExceededSolveBudget)
            return Rejected();

        if (changed.Any(change => change.Interpolation == DimensionInterpolation.SignedSweep &&
            Math.Sign(change.OldValue) != Math.Sign(change.NewValue)))
            return Rejected();

        var accepted = previous;
        var position = 0;
        var step = Substeps / 2;
        var acceptedSteps = 0;
        for (var attempt = 0; attempt < MaximumAttempts && step > 0 && !sparseWork.Exhausted; attempt++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = Math.Min(Substeps, position + step);
            var candidate = TryStep(accepted, next, out var reversed);
            if (candidate is not null)
            {
                if (next == Substeps)
                    return Accepted(candidate, acceptedSteps);

                accepted = candidate;
                position = next;
                acceptedSteps++;
                step = Math.Min(Substeps, step * 2);
            }
            else
            {
                if (folded.IsEmpty && !reversed.IsEmpty)
                    folded = reversed;
                step /= 2;
            }
        }

        // A uniformly stepped retry can leave a stalled numerical path while keeping the
        // authored orientations at each substep. Restart each resolution from the original pose.
        foreach (var divisions in new[] { 2, 4, 8, 16 })
        {
            if (sparseWork.Exhausted)
                break;

            accepted = previous;
            for (var index = 1; index <= divisions; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var candidate = TryStep(accepted, index * Substeps / divisions, out var reversed);
                if (candidate is null)
                {
                    if (folded.IsEmpty && !reversed.IsEmpty)
                        folded = reversed;
                    break;
                }

                if (index == divisions)
                    return Accepted(candidate, divisions - 1);
                accepted = candidate;
            }
        }

        return Rejected();

        SketchSolveResult2d? TryStep(SketchSolveResult2d start, int next, out ImmutableArray<SketchConstraintRef2d> reversed)
        {
            reversed = [];
            SketchSolveResult2d candidate;
            try
            {
                candidate = SolveStep(start, next);
            }
            catch (ArgumentOutOfRangeException error) when (error.ParamName == nameof(SketchSolveRequest2d.CurvePairConstraints))
            {
                // An intermediate slot length can be shorter than the caps in the current pose.
                return null;
            }

            if (!candidate.Succeeded)
                return null;

            reversed = FindFoldedBranches(branches, directions, candidate);
            return reversed.IsEmpty ? candidate : null;
        }

        SketchSolveResult2d SolveStep(SketchSolveResult2d start, int next)
        {
            foreach (var change in changed)
                workspace.SetValue(change.Address, change.At((double)next / Substeps));

            return SolveCore(workspace.CreateRequest(start), nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
                distanceDirections: directions, analyzeRedundancy: next == Substeps,
                sparseEditWork: sparseWork, reportSparseRank: next == Substeps)!;
        }

        SketchSolveResult2d Accepted(SketchSolveResult2d result, int steps) =>
            new(result.Points, result.Segments, result.DegreesOfFreedom, result.Circles, result.Arcs,
                pointDetermined: result.PointDetermined, radiusDetermined: result.RadiusDetermined,
                redundantConstraints: result.RedundantConstraints,
                distanceDirections: CaptureDistanceDirections(branches.Distances, result, directions),
                dimensionContinuationSteps: steps, conics: result.Conics, ellipses: result.Ellipses,
                ellipseRadiusDetermined: result.EllipseRadiusDetermined, controlSplines: result.ControlSplines,
                fitSplines: result.FitSplines);

        SketchSolveResult2d Rejected() => new(previous.Points, previous.Segments, null, previous.Circles, previous.Arcs,
            direct.FailingConstraints.Concat(folded).Distinct().OrderBy(address => address.Family)
                .ThenBy(address => address.Index).ToImmutableArray(), direct.ExceededSolveBudget || sparseWork.Exhausted || sparseWork.DenseRecovery.Exhausted,
            foldedConstraints: folded, conics: previous.Conics, ellipses: previous.Ellipses, controlSplines: previous.ControlSplines,
            fitSplines: previous.FitSplines);
    }

    private sealed class SparseEditWork
    {
        private int _remainingCoordinates = 250_000;

        public bool Exhausted { get; private set; }
        public DenseRecoveryWork DenseRecovery { get; } = new();

        public bool TrySpend(int coordinates)
        {
            if (coordinates > _remainingCoordinates)
            {
                Exhausted = true;
                return false;
            }
            _remainingCoordinates -= coordinates;
            return true;
        }
    }

    private static void ValidateEditBindings(SketchSolveRequest2d request, SketchSolveResult2d previous)
    {
        if (!previous.Succeeded || request.Points.Length != previous.Points.Length ||
            !request.Segments.SequenceEqual(previous.Segments.AsSpan()) ||
            !request.Conics.SequenceEqual(previous.Conics.AsSpan()) ||
            request.Ellipses.Length != previous.Ellipses.Length ||
            request.ControlSplines.Length != previous.ControlSplines.Length ||
            request.FitSplines.Length != previous.FitSplines.Length ||
            request.Circles.Length != previous.Circles.Length || request.Arcs.Length != previous.Arcs.Length)
            throw new ArgumentException("The previous solution must have the request's bindings.", nameof(previous));

        for (var index = 0; index < request.Points.Length; index++)
            if (request.Points[index].IsFixed != previous.Points[index].IsFixed)
                throw new ArgumentException("An edit cannot change which points are fixed.", nameof(previous));

        for (var index = 0; index < request.Circles.Length; index++)
        {
            var circle = request.Circles[index];
            var solved = previous.Circles[index];
            if (circle.Center != solved.Center || circle.IsFixed != solved.IsFixed)
                throw new ArgumentException("An edit cannot change a circle's binding.", nameof(previous));
        }

        for (var index = 0; index < request.Arcs.Length; index++)
        {
            var arc = request.Arcs[index];
            var solved = previous.Arcs[index];
            var sameEnds = (arc.Start == solved.Start && arc.End == solved.End) ||
                (arc.Start == solved.End && arc.End == solved.Start);
            if (arc.Center != solved.Center || arc.IsFixed != solved.IsFixed || !sameEnds)
                throw new ArgumentException("An edit cannot change an arc's binding.", nameof(previous));
        }

        for (var index = 0; index < request.Ellipses.Length; index++)
        {
            var ellipse = request.Ellipses[index];
            var solved = previous.Ellipses[index];
            if (ellipse.Center != solved.Center || ellipse.MajorAxisEnd != solved.MajorAxisEnd || ellipse.IsFixed != solved.IsFixed)
                throw new ArgumentException("An edit cannot change an ellipse's binding.", nameof(previous));
        }

        for (var index = 0; index < request.ControlSplines.Length; index++)
            if (!request.ControlSplines[index].HasSameBinding(previous.ControlSplines[index]))
                throw new ArgumentException("An edit cannot change a control spline's binding.", nameof(previous));
        for (var index = 0; index < request.FitSplines.Length; index++)
            if (!request.FitSplines[index].HasSameBinding(previous.FitSplines[index]))
                throw new ArgumentException("An edit cannot change a fit spline's binding.", nameof(previous));
    }

    private enum DimensionInterpolation
    {
        Linear,
        WrappedAngle,
        SignedSweep,
    }

    private readonly record struct DimensionChange(SketchConstraintRef2d Address, double OldValue, double NewValue,
        DimensionInterpolation Interpolation)
    {
        public double At(double fraction) => fraction == 1 ? NewValue :
            OldValue + fraction * (Interpolation == DimensionInterpolation.WrappedAngle
                ? SketchAngles2d.Wrap(NewValue - OldValue) : NewValue - OldValue);
    }

    private sealed class DimensionWorkspace(SketchSolveRequest2d request)
    {
        public PointConstraint2d[] Points { get; } = request.PointConstraints.ToArray();
        public SegmentConstraint2d[] Segments { get; } = request.SegmentConstraints.ToArray();
        private readonly SegmentRelation2d[] _segmentRelations = request.SegmentRelations.ToArray();
        private readonly CircleConstraint2d[] _circles = request.CircleConstraints.ToArray();
        private readonly ArcConstraint2d[] _arcs = request.ArcConstraints.ToArray();
        private readonly EllipseRadiusConstraint2d[] _ellipseRadii = request.EllipseRadii.ToArray();
        public PointCurveConstraint2d[] PointCurves { get; } = request.PointCurveConstraints.ToArray();
        public CurvePairConstraint2d[] CurvePairs { get; } = request.CurvePairConstraints.ToArray();
        private readonly SketchPatternPoint2d[] _patternPoints = request.PatternPoints.ToArray();
        private readonly SketchConstraintRef2d[] _order = request.ConstraintOrder.ToArray();

        public SketchSolveRequest2d CreateRequest(SketchSolveResult2d pose) => new(pose.Points.AsSpan())
        {
            Segments = pose.Segments.AsSpan(),
            Circles = pose.Circles.AsSpan(),
            Arcs = pose.Arcs.AsSpan(),
            Conics = pose.Conics.AsSpan(),
            Ellipses = pose.Ellipses.AsSpan(),
            EllipseRadii = _ellipseRadii,
            ControlSplines = pose.ControlSplines.AsSpan(),
            FitSplines = pose.FitSplines.AsSpan(),
            PointConstraints = Points,
            SegmentConstraints = Segments,
            SegmentRelations = _segmentRelations,
            CircleConstraints = _circles,
            ArcConstraints = _arcs,
            PointCurveConstraints = PointCurves,
            CurvePairConstraints = CurvePairs,
            PatternPoints = _patternPoints,
            ConstraintOrder = _order,
        };

        public bool TryGetValue(SketchConstraintRef2d address, out double value, out DimensionInterpolation interpolation)
        {
            var index = address.Index;
            interpolation = DimensionInterpolation.Linear;
            switch (address.Family)
            {
                case SketchConstraintFamily2d.Point when Points[index].Kind is
                    PointConstraintKind.Distance or PointConstraintKind.DistanceX or PointConstraintKind.DistanceY:
                    value = Points[index].Value;
                    return true;
                case SketchConstraintFamily2d.Segment when Segments[index].Kind is SegmentConstraintKind.Length or SegmentConstraintKind.Angle:
                    value = Segments[index].Value;
                    if (Segments[index].Kind == SegmentConstraintKind.Angle)
                        interpolation = DimensionInterpolation.WrappedAngle;
                    return true;
                case SketchConstraintFamily2d.SegmentRelation when _segmentRelations[index].Kind == SegmentRelationKind.Angle:
                    value = _segmentRelations[index].Value;
                    interpolation = DimensionInterpolation.WrappedAngle;
                    return true;
                case SketchConstraintFamily2d.Circle when _circles[index].Kind is CircleConstraintKind.Radius or CircleConstraintKind.Diameter:
                    value = _circles[index].Value;
                    return true;
                case SketchConstraintFamily2d.Arc:
                    value = _arcs[index].Value;
                    if (_arcs[index].Kind == ArcConstraintKind.Sweep)
                        interpolation = DimensionInterpolation.SignedSweep;
                    return true;
                case SketchConstraintFamily2d.EllipseRadius:
                    value = _ellipseRadii[index].Value;
                    return true;
                case SketchConstraintFamily2d.PointCurve when PointCurves[index].Kind is PointCurveConstraintKind.PointAlong or
                    PointCurveConstraintKind.LineDistance or PointCurveConstraintKind.LinearDiameter or PointCurveConstraintKind.RoundDistance:
                    value = PointCurves[index].Value;
                    return true;
                case SketchConstraintFamily2d.CurvePair when CurvePairs[index].Kind is CurvePairConstraintKind.LineRoundDistance or
                    CurvePairConstraintKind.RoundDistance or CurvePairConstraintKind.SlotOverallLength:
                    value = CurvePairs[index].Value;
                    return true;
                default:
                    value = 0;
                    return false;
            }
        }

        public void SetValue(SketchConstraintRef2d address, double value)
        {
            var index = address.Index;
            switch (address.Family)
            {
                case SketchConstraintFamily2d.Point: Points[index] = Points[index] with { Value = value }; break;
                case SketchConstraintFamily2d.Segment: Segments[index] = Segments[index] with { Value = value }; break;
                case SketchConstraintFamily2d.SegmentRelation: _segmentRelations[index] = _segmentRelations[index] with { Value = value }; break;
                case SketchConstraintFamily2d.Circle: _circles[index] = _circles[index] with { Value = value }; break;
                case SketchConstraintFamily2d.Arc: _arcs[index] = _arcs[index] with { Value = value }; break;
                case SketchConstraintFamily2d.EllipseRadius: _ellipseRadii[index] = _ellipseRadii[index] with { Value = value }; break;
                case SketchConstraintFamily2d.PointCurve: PointCurves[index] = PointCurves[index] with { Value = value }; break;
                case SketchConstraintFamily2d.CurvePair: CurvePairs[index] = CurvePairs[index] with { Value = value }; break;
            }
        }
    }
}
