using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Solves driving constraints on points and curves in a planar sketch.</summary>
public static partial class SketchConstraintSolver
{
    private const double MaximumCoordinate = 1e9;

    /// <summary>Returns positions that satisfy the supplied point constraints.</summary>
    /// <param name="points">The starting positions and fixed flags in stable index order.</param>
    /// <param name="constraints">The driving relations between the supplied points.</param>
    /// <returns>The solved positions and local degrees of freedom, or the original positions if the solve fails.</returns>
    /// <remarks>See <see cref="Solve(ReadOnlySpan{SketchPoint2d}, ReadOnlySpan{PointConstraint2d}, CancellationToken)"/> for limits.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A point, relation or distance is invalid.</exception>
    public static SketchSolveResult2d Solve(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<PointConstraint2d> constraints) =>
        Solve(points, constraints, CancellationToken.None);

    /// <summary>Returns positions that satisfy the point constraints, with support for cancellation.</summary>
    /// <param name="points">The starting positions and fixed flags in stable index order.</param>
    /// <param name="constraints">The driving relations between the supplied points.</param>
    /// <param name="cancellationToken">The token to observe while solving.</param>
    /// <returns>The solved positions and local degrees of freedom, or the original positions if the solve fails.</returns>
    /// <remarks>
    /// Coordinates must be finite and within ±10⁹ sketch units. Fixed coordinates must agree exactly
    /// within each coordinate group. Other coordinates start at their group means for nonlinear solving.
    /// Distances at most 10⁻⁹ units hold the measured coordinates equal. A positive axis distance
    /// starting from equal coordinates opens towards increasing coordinates from the first point to the second.
    /// Each nonlinear component is limited to 16,000 residual rows, 4,000 participating free coordinates,
    /// and 80 damped iterations per solve attempt. Large components also have sparse factor and rank work limits.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A point, relation or distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d Solve(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<PointConstraint2d> constraints,
        CancellationToken cancellationToken) =>
        SolveCore(new(points) { PointConstraints = constraints }, nameof(constraints), cancellationToken)!;

    /// <summary>Returns positions that satisfy point and finite segment constraints in one solve.</summary>
    /// <param name="points">The starting positions and fixed flags in stable index order.</param>
    /// <param name="segments">The segments bound to distinct endpoints in the supplied points.</param>
    /// <param name="pointConstraints">The driving relations between points.</param>
    /// <param name="segmentConstraints">The driving lengths, alignments and directions of the supplied segments.</param>
    /// <param name="cancellationToken">The token to observe while solving.</param>
    /// <returns>The points, segment bindings and local degrees of freedom. A failed solve retains the original points.</returns>
    /// <remarks>
    /// Point and segment constraints use the same coordinate limits and per-component solve budget.
    /// A segment length at most 10⁻⁹ units holds its two endpoints coincident. For a positive length
    /// on a collapsed segment, supply an initial direction or a constraint that separates its endpoints.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A point, segment, relation or distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d Solve(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<SketchSegment2d> segments,
        ReadOnlySpan<PointConstraint2d> pointConstraints, ReadOnlySpan<SegmentConstraint2d> segmentConstraints,
        CancellationToken cancellationToken = default) =>
        SolveCore(new SketchSolveRequest2d(points)
        {
            Segments = segments,
            PointConstraints = pointConstraints,
            SegmentConstraints = segmentConstraints,
        }, nameof(pointConstraints), cancellationToken)!;

    /// <summary>Solves the point and curve constraints in one planar request.</summary>
    /// <param name="request">The entities and driving constraints, addressed by their indices.</param>
    /// <param name="cancellationToken">The token to observe while solving.</param>
    /// <returns>The current geometry and degrees of freedom, or the original geometry if solving fails.</returns>
    /// <remarks>Each independent nonlinear component has its own solve budget. A failure in any component
    /// returns the original geometry for the whole request.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The request contains an invalid index, entity, dimension, or constraint order.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchSolveResult2d Solve(SketchSolveRequest2d request, CancellationToken cancellationToken = default) =>
        SolveCore(request, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken)!;

    private static SketchSolveResult2d? SolveCore(SketchSolveRequest2d request, string pointConstraintsParameter,
        CancellationToken cancellationToken, ConstraintInspection? inspection = null,
        IReadOnlyDictionary<SketchConstraintRef2d, Vector2d>? distanceDirections = null, bool analyzeRedundancy = true,
        ReadOnlySpan<SketchPointTarget2d> pointHolds = default, FeasiblePointMotion? pointMotion = null,
        OffsetHolds? offsetHolds = null, SparseEditWork? sparseEditWork = null, bool reportSparseRank = true)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var points = request.Points;
        var segments = request.Segments;
        var pointConstraints = request.PointConstraints;
        var segmentConstraints = request.SegmentConstraints;
        var diagnostics = new SolveDiagnostics();
        var exactRelations = new List<ExactRelation>();
        var constraintOrder = ValidateConstraintOrder(request, cancellationToken);
        List<DistanceRelation>? distances = null;
        List<(SegmentConstraint2d Constraint, int Index)>? segmentAngles = null;
        var x = new CoordinateGroups(points.Length);
        var y = new CoordinateGroups(points.Length);

        foreach (var segment in segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)segment.Start >= (uint)points.Length || (uint)segment.End >= (uint)points.Length || segment.Start == segment.End)
                throw new ArgumentOutOfRangeException(nameof(segments), "A segment must refer to two distinct points.");
        }

        for (var index = 0; index < pointConstraints.Length; index++)
        {
            var constraint = pointConstraints[index];
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)constraint.First >= (uint)points.Length || (uint)constraint.Second >= (uint)points.Length)
                throw new ArgumentOutOfRangeException(pointConstraintsParameter, "A constraint refers to an unknown point.");

            AddRelation(constraint, pointConstraintsParameter, new(SketchConstraintFamily2d.Point, index));
        }

        for (var index = 0; index < segmentConstraints.Length; index++)
        {
            var constraint = segmentConstraints[index];
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)constraint.Segment >= (uint)segments.Length)
                throw new ArgumentOutOfRangeException(nameof(segmentConstraints), "A constraint refers to an unknown segment.");

            if (constraint.Kind == SegmentConstraintKind.Angle)
            {
                ValidateAngle(constraint.Value, nameof(segmentConstraints));
                (segmentAngles ??= []).Add((constraint, index));
                continue;
            }

            var segment = segments[constraint.Segment];
            var kind = constraint.Kind switch
            {
                SegmentConstraintKind.Length => PointConstraintKind.Distance,
                SegmentConstraintKind.Horizontal => PointConstraintKind.Horizontal,
                SegmentConstraintKind.Vertical => PointConstraintKind.Vertical,
                _ => throw new ArgumentOutOfRangeException(nameof(segmentConstraints), "The segment constraint kind is unsupported."),
            };
            AddRelation(new(kind, segment.Start, segment.End) { Value = constraint.Value }, nameof(segmentConstraints),
                new(SketchConstraintFamily2d.Segment, index), opensCollapsedDistance: false);
        }

        foreach (var relation in request.SegmentRelations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)relation.First >= (uint)segments.Length || (uint)relation.Second >= (uint)segments.Length)
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.SegmentRelations), "A relation refers to an unknown segment.");

            switch (relation.Kind)
            {
                case SegmentRelationKind.Parallel:
                case SegmentRelationKind.Perpendicular:
                case SegmentRelationKind.Collinear:
                case SegmentRelationKind.EqualLength:
                    break;
                case SegmentRelationKind.Angle:
                    ValidateAngle(relation.Value, nameof(SketchSolveRequest2d.SegmentRelations));
                    break;
                case SegmentRelationKind.Symmetric:
                    if ((uint)relation.Axis >= (uint)segments.Length || relation.Axis == relation.First ||
                        relation.Axis == relation.Second || relation.First == relation.Second)
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.SegmentRelations),
                            "Line symmetry needs two segments and a distinct reference axis.");
                    if (!HasDirection(segments[relation.First], points) || !HasDirection(segments[relation.Second], points) ||
                        !HasDirection(segments[relation.Axis], points))
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.SegmentRelations),
                            "A line in a symmetry must have a nonzero initial direction.");
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.SegmentRelations), "The segment relation kind is unsupported.");
            }
        }

        foreach (var point in points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsCoordinateValid(point.Position.X) || !IsCoordinateValid(point.Position.Y))
                throw new ArgumentOutOfRangeException(nameof(points), "Sketch coordinates must be finite and within ±10⁹.");
        }

        ValidateConics(request, cancellationToken);
        var fixedSplinePoints = ValidateControlSplines(request, cancellationToken);
        var fixedFitPoints = ValidateFitSplines(request, cancellationToken);
        JoinFitSplineClosures(request.FitSplines, x, y);
        var ellipseRadii = PrepareEllipses(request, cancellationToken, out var fixedEllipsePoints);
        ValidatePointCurveConstraints(request, cancellationToken);
        ValidatePatternPoints(request, cancellationToken);
        var segmentSnapshot = ImmutableArray.Create(segments);
        var circles = ImmutableArray.Create(request.Circles);
        var arcs = ImmutableArray.Create(request.Arcs);
        var conics = ImmutableArray.Create(request.Conics);
        var ellipses = ImmutableArray.Create(request.Ellipses);
        var controlSplines = ImmutableArray.Create(request.ControlSplines);
        var fitSplines = ImmutableArray.Create(request.FitSplines);
        var preparedArcs = PrepareArcs(arcs, request.ArcConstraints, points, cancellationToken, out var fixedArcPoints);
        var solvedCircles = SolveCircles(circles, request.CircleConstraints, x, y, points.Length, exactRelations, diagnostics, cancellationToken,
            out var fixedCenters, out var radiusFreedom, out var radiusGroups, out var inconsistentRadii, offsetHolds?.Radii);
        ValidateCurvePairConstraints(request, x, y, exactRelations, cancellationToken);

        if (inspection is not null)
        {
            AnalyzeConstraints(request, ImmutableArray.Create(points), circles, arcs, ellipses, distances, segmentAngles, fixedCenters,
                fixedArcPoints, fixedEllipsePoints, fixedSplinePoints, fixedFitPoints, exactRelations, constraintOrder, cancellationToken,
                inspection, offsetHolds);
            return null;
        }

        for (var index = 0; index < points.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = points[index];
            var isFixed = point.IsFixed || fixedCenters?[index] == true || fixedArcPoints?[index] == true ||
                fixedEllipsePoints?[index] == true || fixedSplinePoints?[index] == true || fixedFitPoints?[index] == true ||
                offsetHolds?.Points[index] == true;
            x.Include(index, point.Position.X, isFixed);
            y.Include(index, point.Position.Y, isFixed);
        }

        foreach (var hold in pointHolds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            x.Include(hold.Point, hold.Position.X, isFixed: true);
            y.Include(hold.Point, hold.Position.Y, isFixed: true);
        }

        var conflictingX = x.ReportAnchorConflicts(diagnostics, cancellationToken);
        var conflictingY = y.ReportAnchorConflicts(diagnostics, cancellationToken);
        var exactConflict = inconsistentRadii || conflictingX || conflictingY;

        var freedom = x.CountUnfixed() + y.CountUnfixed() + radiusFreedom + ellipseRadii.CountUnfixed();
        if (distances is not null || !arcs.IsEmpty || segmentAngles is not null ||
            !request.SegmentRelations.IsEmpty || !request.PointCurveConstraints.IsEmpty || !request.CurvePairConstraints.IsEmpty ||
            !request.PatternPoints.IsEmpty || !request.EllipseRadii.IsEmpty || pointMotion is not null)
        {
            var solved = SolveNonlinear(request, distances, preparedArcs, segmentAngles, x, y, solvedCircles, radiusGroups,
                ellipses, ellipseRadii, diagnostics, cancellationToken, out var rank, out var coupledCircles, out var coupledEllipses,
                out var determinedVariables,
                distanceDirections: distanceDirections, pointMotion: pointMotion, exactConflict: exactConflict,
                derivedArcs: offsetHolds?.Arcs, sparseEditWork: sparseEditWork, reportSparseRank: reportSparseRank);
            return solved.IsDefault
                ? Failure(points)
                : Success(request, solved, freedom - rank, coupledCircles, preparedArcs, coupledEllipses, determinedVariables);
        }

        if (exactConflict)
            return Failure(points);

        var solution = ImmutableArray.CreateBuilder<SketchPoint2d>(points.Length);
        for (var index = 0; index < points.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = points[index];
            solution.Add(point.IsFixed ? point : new(new(x.GetValue(index), y.GetValue(index))));
        }

        return Success(request, solution.MoveToImmutable(), freedom, solvedCircles, preparedArcs, ellipses, null);

        SketchSolveResult2d Success(SketchSolveRequest2d input, ImmutableArray<SketchPoint2d> positions, int degreesOfFreedom,
            ImmutableArray<SketchCircle2d> resultCircles, ImmutableArray<SketchArc2d> resultArcs, ImmutableArray<SketchEllipse2d> resultEllipses,
            HashSet<(CoordinateGroups Axis, int Root)>? determinedVariables)
        {
            if (!FitSplinesRemainValid(fitSplines.AsSpan(), positions.AsSpan(), cancellationToken))
                return Failure(input.Points);

            var determinedPoints = ImmutableArray.CreateBuilder<bool>(positions.Length);
            for (var index = 0; index < positions.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                determinedPoints.Add(IsDetermined(x, index) && IsDetermined(y, index));
            }

            var determinedRadii = ImmutableArray.CreateBuilder<bool>(resultCircles.Length);
            for (var index = 0; index < resultCircles.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                determinedRadii.Add(IsDetermined(radiusGroups!, index));
            }

            var determinedEllipseRadii = ImmutableArray.CreateBuilder<bool>(resultEllipses.Length);
            for (var index = 0; index < resultEllipses.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                determinedEllipseRadii.Add(IsDetermined(ellipseRadii, index));
            }

            var redundant = analyzeRedundancy ? AnalyzeConstraints(input, positions, resultCircles, resultArcs, resultEllipses,
                distances, segmentAngles, fixedCenters, fixedArcPoints, fixedEllipsePoints, fixedSplinePoints, fixedFitPoints,
                exactRelations, constraintOrder,
                cancellationToken, offsetHolds: offsetHolds) : [];
            return new(positions, segmentSnapshot, degreesOfFreedom, resultCircles, resultArcs,
                pointDetermined: determinedPoints.MoveToImmutable(), radiusDetermined: determinedRadii.MoveToImmutable(),
                redundantConstraints: redundant, conics: conics, ellipses: resultEllipses,
                ellipseRadiusDetermined: determinedEllipseRadii.MoveToImmutable(), controlSplines: controlSplines, fitSplines: fitSplines);

            bool IsDetermined(CoordinateGroups axis, int index)
            {
                var (root, _, freeMembers) = axis.GetCoordinate(index);
                return freeMembers == 0 || determinedVariables?.Contains((axis, root)) == true;
            }
        }

        SketchSolveResult2d Failure(ReadOnlySpan<SketchPoint2d> original) =>
            new(ImmutableArray.Create(original), segmentSnapshot, null, circles, arcs, diagnostics.Snapshot(),
                diagnostics.ExceededBudget, conics: conics, ellipses: ellipses, controlSplines: controlSplines, fitSplines: fitSplines);

        void AddRelation(PointConstraint2d constraint, string parameter, SketchConstraintRef2d owner,
            bool opensCollapsedDistance = true)
        {
            switch (constraint.Kind)
            {
                case PointConstraintKind.Distance:
                case PointConstraintKind.DistanceX:
                case PointConstraintKind.DistanceY:
                    var maximumDistance = constraint.Kind == PointConstraintKind.Distance
                        ? double.Hypot(2 * MaximumCoordinate, 2 * MaximumCoordinate)
                        : 2 * MaximumCoordinate;
                    if (!double.IsFinite(constraint.Value) || constraint.Value < 0 || constraint.Value > maximumDistance)
                        throw new ArgumentOutOfRangeException(parameter, "A driving distance is outside the supported range.");

                    if (constraint.Value > ResidualTolerance)
                    {
                        (distances ??= []).Add(new(constraint, opensCollapsedDistance, owner));
                        break;
                    }

                    if (constraint.Kind == PointConstraintKind.DistanceX)
                        goto case PointConstraintKind.Vertical;
                    if (constraint.Kind == PointConstraintKind.DistanceY)
                        goto case PointConstraintKind.Horizontal;

                    goto case PointConstraintKind.Coincident;
                case PointConstraintKind.Coincident:
                    exactRelations.Add(new(ExactAxis.Position, constraint.First, constraint.Second, owner));
                    x.Join(constraint.First, constraint.Second, owner);
                    y.Join(constraint.First, constraint.Second, owner);
                    break;
                case PointConstraintKind.Horizontal:
                    exactRelations.Add(new(ExactAxis.Y, constraint.First, constraint.Second, owner));
                    y.Join(constraint.First, constraint.Second, owner);
                    break;
                case PointConstraintKind.Vertical:
                    exactRelations.Add(new(ExactAxis.X, constraint.First, constraint.Second, owner));
                    x.Join(constraint.First, constraint.Second, owner);
                    break;
                default:
                    throw new ArgumentOutOfRangeException(parameter, "The point constraint kind is unsupported.");
            }
        }
    }

    private static void ValidateAngle(double value, string parameter)
    {
        if (!(Math.Abs(value) <= MaximumCoordinate))
            throw new ArgumentOutOfRangeException(parameter, "The driving angle is outside the supported range.");
    }

    private static bool IsCoordinateValid(double value) => Math.Abs(value) <= MaximumCoordinate;

    private static bool HasDirection(SketchSegment2d segment, ReadOnlySpan<SketchPoint2d> points) =>
        points[segment.Start].Position.DistanceTo(points[segment.End].Position) > SketchCurveMeasurements2d.MinimumLength;

    private sealed partial class CoordinateGroups
    {
        private readonly int[] _parents;
        private readonly double[] _sums;
        private readonly FixedCoordinate?[] _fixedValues;

        public CoordinateGroups(int count)
        {
            _parents = new int[count];
            Array.Fill(_parents, -1);
            _sums = new double[count];
            _fixedValues = new FixedCoordinate?[count];
        }

        public void Join(int first, int second, SketchConstraintRef2d? owner = null)
        {
            var a = Find(first);
            var b = Find(second);
            if (a == b)
                return;

            if (owner is { } constraint)
                (_joins ??= []).Add(new(first, second, constraint));

            // Root entries store the negative group size, which keeps joins shallow.
            if (_parents[a] > _parents[b])
                (a, b) = (b, a);

            _parents[a] += _parents[b];
            _parents[b] = a;
        }

        public void Include(int index, double position, bool isFixed, double fixedTolerance = 0)
        {
            var root = Find(index);
            if (isFixed)
            {
                if (_fixedValues[root] is { } existing && Math.Abs(existing.Value - position) > fixedTolerance)
                {
                    (_anchorConflicts ??= []).Add(index);
                    return;
                }

                _fixedValues[root] ??= new(index, position);
            }

            _sums[root] += position;
        }

        public double GetValue(int index)
        {
            var root = Find(index);
            return _fixedValues[root]?.Value ?? _sums[root] / -_parents[root];
        }

        public (int Root, double Initial, int FreeMembers) GetCoordinate(int index)
        {
            var root = Find(index);
            var fixedValue = _fixedValues[root];
            return fixedValue is { } anchor ? (root, anchor.Value, 0) : (root, _sums[root] / -_parents[root], -_parents[root]);
        }

        public void SetFixedValue(int index, double value) => _fixedValues[Find(index)] = new(index, value);

        public int CountUnfixed()
        {
            var count = 0;
            for (var index = 0; index < _parents.Length; index++)
            {
                if (_parents[index] < 0 && !_fixedValues[index].HasValue)
                    count++;
            }

            return count;
        }

        private int Find(int index)
        {
            while (_parents[index] >= 0)
            {
                var parent = _parents[index];
                if (_parents[parent] >= 0)
                    _parents[index] = _parents[parent];

                index = parent;
            }

            return index;
        }
    }
}
