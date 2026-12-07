using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double ResidualTolerance = 1e-9;
    private const int MaximumDenseRows = 128;
    private const int MaximumDenseCoordinates = 64;
    private const int MaximumNonlinearRows = 16_000;
    private const int MaximumNonlinearCoordinates = 4_000;
    private const int MaximumNonlinearIterations = 80;

    private static ImmutableArray<SketchPoint2d> SolveNonlinear(SketchSolveRequest2d request,
        List<DistanceRelation>? distances, ImmutableArray<SketchArc2d> arcs,
        List<(SegmentConstraint2d Constraint, int Index)>? segmentAngles,
        CoordinateGroups x, CoordinateGroups y, ImmutableArray<SketchCircle2d> circles, CoordinateGroups? radiusGroups,
        ImmutableArray<SketchEllipse2d> ellipses, CoordinateGroups ellipseRadii,
        SolveDiagnostics diagnostics, CancellationToken cancellationToken, out int rank, out ImmutableArray<SketchCircle2d> solvedCircles,
        out ImmutableArray<SketchEllipse2d> solvedEllipses, out HashSet<(CoordinateGroups Axis, int Root)>? determinedVariables,
        RedundancyPass? redundancy = null,
        IReadOnlyDictionary<SketchConstraintRef2d, Vector2d>? distanceDirections = null,
        FeasiblePointMotion? pointMotion = null, bool exactConflict = false, bool[]? derivedArcs = null,
        SparseEditWork? sparseEditWork = null, bool reportSparseRank = true)
    {
        rank = 0;
        solvedCircles = circles;
        solvedEllipses = ellipses;
        determinedVariables = null;
        var points = request.Points;
        var segments = request.Segments;
        var dimensions = request.ArcConstraints;
        var distanceCount = distances?.Count ?? 0;
        var segmentRows = (long)(segmentAngles?.Count ?? 0) + request.SegmentRelations.Length;
        var hasLineSymmetry = false;
        foreach (var relation in request.SegmentRelations)
        {
            if (relation.Kind is SegmentRelationKind.Collinear or SegmentRelationKind.Symmetric)
                segmentRows++;
            hasLineSymmetry |= relation.Kind == SegmentRelationKind.Symmetric;
        }

        var pointCurveRows = 0L;
        foreach (var relation in request.PointCurveConstraints)
            pointCurveRows += PointCurveRowCount(relation.Kind);

        var curvePairRows = 0;
        var continuityRows = 0L;
        var ellipseRows = (long)request.EllipseRadii.Length;
        foreach (var relation in request.CurvePairConstraints)
            if (relation.Kind == CurvePairConstraintKind.EqualEllipseAxes)
                ellipseRows += 2;
            else if (relation.Kind == CurvePairConstraintKind.EqualEllipseMinorRadius)
                ellipseRows++;
            else if (UsesContactEquation(relation))
                continuityRows += 3;
            else if (relation.Kind != CurvePairConstraintKind.Concentric)
                curvePairRows++;

        var rowCount = distanceCount + (long)arcs.Length + dimensions.Length + ellipseRows + segmentRows + pointCurveRows + curvePairRows +
            continuityRows +
            2L * request.PatternPoints.Length;
        if (rowCount > int.MaxValue)
        {
            diagnostics.ExceededBudget = true;
            return default;
        }

        var columns = new Dictionary<(CoordinateGroups Axis, int Root), int>();
        var coordinates = new List<SolveCoordinate>();
        var operands = new List<int>(12);
        var readsExactConflict = false;
        var blocks = new List<ResidualBlock>();
        var radiusMinimums = new Dictionary<int, double>();
        var constantZero = new SolveCoordinate(-1, 0, 0);
        var linearEquations = new List<LinearEquation>();
        var equations = new DistanceEquation[distanceCount];
        for (var index = 0; index < equations.Length; index++)
        {
            var (distance, opensCollapsed, owner) = distances![index];
            var measuresX = distance.Kind != PointConstraintKind.DistanceY &&
                x.GetCoordinate(distance.First).Root != x.GetCoordinate(distance.Second).Root;
            var measuresY = distance.Kind != PointConstraintKind.DistanceX &&
                y.GetCoordinate(distance.First).Root != y.GetCoordinate(distance.Second).Root;
            equations[index] = new(
                measuresX ? Bind(x, distance.First, true) : constantZero,
                measuresY ? Bind(y, distance.First, true) : constantZero,
                measuresX ? Bind(x, distance.Second, true) : constantZero,
                measuresY ? Bind(y, distance.Second, true) : constantZero,
                distance.Kind, distance.Value, opensCollapsed,
                distanceDirections is not null && distanceDirections.TryGetValue(owner, out var opening) ? opening : default);
            AddBlock(ResidualFamily.Distance, index, owner: owner);
        }

        var arcEquations = new ArcEquation[arcs.Length + dimensions.Length];
        var drivenArcRadii = new double?[arcs.Length];
        var arcBlockStart = blocks.Count;
        for (var index = 0; index < arcs.Length; index++)
        {
            var arc = arcs[index];
            arcEquations[index] = new(BindPoint(arc.Center), BindPoint(arc.Start), BindPoint(arc.End), null, 0, 0);
            AddBlock(ResidualFamily.Arc, index);
        }

        for (var index = 0; index < dimensions.Length; index++)
        {
            var dimension = dimensions[index];
            var arc = arcs[dimension.Arc];
            if (dimension.Kind is ArcConstraintKind.Radius or ArcConstraintKind.Diameter)
                drivenArcRadii[dimension.Arc] = dimension.Kind == ArcConstraintKind.Radius ? dimension.Value : dimension.Value / 2;

            var scale = Math.Max(1, points[arc.Center].Position.DistanceTo(points[arc.Start].Position));
            arcEquations[arcs.Length + index] = arcEquations[dimension.Arc] with
            {
                Kind = dimension.Kind,
                Target = dimension.Value,
                SweepScale = arc.IsReversed ? -scale : scale,
            };
            blocks.Add(blocks[arcBlockStart + dimension.Arc] with
            {
                FirstRow = arcs.Length + index,
                Owner = new(SketchConstraintFamily2d.Arc, index),
            });
        }

        if (derivedArcs is not null)
            blocks.RemoveAll(block => block.Family == ResidualFamily.Arc && block.Owner is null && derivedArcs[block.FirstRow]);

        var segmentEquations = new SegmentEquation[(int)segmentRows];
        var segmentRow = 0;
        if (segmentAngles is not null)
        {
            foreach (var (angle, index) in segmentAngles)
            {
                var segment = segments[angle.Segment];
                var length = points[segment.Start].Position.DistanceTo(points[segment.End].Position);
                var firstRow = segmentRow;
                segmentEquations[segmentRow++] = new(BindSegment(segment), default, SegmentEquationKind.AxisAngle,
                    angle.Value, Math.Max(length, 1), OriginalFirstLength: length);
                AddBlock(ResidualFamily.Segment, firstRow, owner: new SketchConstraintRef2d(SketchConstraintFamily2d.Segment, index));
            }
        }

        for (var index = 0; index < request.SegmentRelations.Length; index++)
        {
            var relation = request.SegmentRelations[index];
            var firstRow = segmentRow;
            var first = BindSegment(segments[relation.First]);
            var second = BindSegment(segments[relation.Second]);
            var kind = relation.Kind switch
            {
                SegmentRelationKind.Angle => SegmentEquationKind.IncludedAngle,
                SegmentRelationKind.Parallel => SegmentEquationKind.Parallel,
                SegmentRelationKind.Perpendicular => SegmentEquationKind.Perpendicular,
                SegmentRelationKind.EqualLength => SegmentEquationKind.EqualLength,
                SegmentRelationKind.Symmetric => SegmentEquationKind.SymmetricStart,
                _ => SegmentEquationKind.CollinearStart,
            };
            var target = relation.Value + (relation.Flip ? Math.PI : 0);
            var axis = kind == SegmentEquationKind.SymmetricStart ? BindSegment(segments[relation.Axis]) : default;
            var angleScale = kind == SegmentEquationKind.IncludedAngle
                ? Math.Max(0.5 * (first.InitialLength + second.InitialLength), 1e-6) : 0;
            var firstLength = kind == SegmentEquationKind.IncludedAngle ? SegmentLength(segments[relation.First], points) : 0;
            var secondLength = kind == SegmentEquationKind.IncludedAngle ? SegmentLength(segments[relation.Second], points) : 0;
            segmentEquations[segmentRow++] = new(first, second, kind, target, angleScale, axis, firstLength, secondLength);
            if (kind == SegmentEquationKind.CollinearStart)
                segmentEquations[segmentRow++] = new(first, second, SegmentEquationKind.CollinearEnd);
            else if (kind == SegmentEquationKind.SymmetricStart)
                segmentEquations[segmentRow++] = new(first, second, SegmentEquationKind.SymmetricEnd, Axis: axis);
            AddBlock(ResidualFamily.Segment, firstRow, segmentRow - firstRow,
                new(SketchConstraintFamily2d.SegmentRelation, index));
        }

        var pointCurveEquations = new PointCurveEquation[(int)pointCurveRows];
        var pointCurveRow = 0;
        for (var index = 0; index < request.PointCurveConstraints.Length; index++)
        {
            var constraint = request.PointCurveConstraints[index];
            var firstRow = pointCurveRow;
            var point = BindPoint(constraint.Point);
            var curve = constraint.Curve;
            if (curve.Kind is SketchCurveKind2d.Conic or SketchCurveKind2d.Ellipse or SketchCurveKind2d.ControlSpline or
                SketchCurveKind2d.FitSpline)
            {
                var along = constraint.Kind == PointCurveConstraintKind.PointAlong;
                IFreeformPointEquation freeform;
                if (curve.Kind == SketchCurveKind2d.Conic)
                {
                    var conic = request.Conics[curve.Index];
                    var binding = new BoundConic(BindPoint(conic.Start), BindPoint(conic.Apex), BindPoint(conic.End),
                        SketchConicGeometry.Weight(conic.Rho));
                    freeform = new ConicPointEquation(point, binding, along, constraint.Value);
                }
                else if (curve.Kind == SketchCurveKind2d.Ellipse)
                    freeform = new EllipsePointEquation(point, BindEllipse(curve.Index), along, constraint.Value);
                else if (curve.Kind == SketchCurveKind2d.ControlSpline)
                {
                    var spline = request.ControlSplines[curve.Index];
                    freeform = new ControlSplinePointEquation(point, BindPoints(spline.Points.AsSpan()), spline, along, constraint.Value,
                        cancellationToken);
                }
                else
                {
                    var spline = request.FitSplines[curve.Index];
                    freeform = new FitSplinePointEquation(point, BindPoints(spline.Points.AsSpan()),
                        BindPoints(spline.TangentHandles.AsSpan()), spline.IsPeriodic, along, constraint.Value, cancellationToken);
                }

                var row = new PointCurveEquation(point, default, default, default, PointCurveEquationKind.Freeform,
                    Freeform: freeform);
                pointCurveEquations[pointCurveRow++] = row;
                if (along)
                    pointCurveEquations[pointCurveRow++] = row with { SecondRow = true };
                AddBlock(ResidualFamily.PointCurve, firstRow, pointCurveRow - firstRow,
                    new(SketchConstraintFamily2d.PointCurve, index));
                continue;
            }

            var onSegment = curve.Kind == SketchCurveKind2d.Segment;
            var onCircle = curve.Kind == SketchCurveKind2d.Circle;
            var arc = curve.Kind == SketchCurveKind2d.Arc ? arcs[curve.Index] : default;
            var span = curve.Kind switch
            {
                SketchCurveKind2d.Segment => BindSegment(segments[curve.Index]),
                SketchCurveKind2d.Arc => new BoundSegment(BindPoint(arc.Start), BindPoint(arc.End)),
                _ => default,
            };
            var center = onSegment ? default : BindPoint(onCircle ? circles[curve.Index].Center : arc.Center);
            var radius = onCircle ? BindRadius(curve.Index, addColumn: true) : default;
            var other = constraint.Kind == PointCurveConstraintKind.Symmetric ? BindPoint(constraint.OtherPoint) : default;
            var kind = constraint.Kind switch
            {
                PointCurveConstraintKind.OnCurve when onSegment => PointCurveEquationKind.LineGap,
                PointCurveConstraintKind.OnCurve or PointCurveConstraintKind.RoundDistance =>
                    onCircle ? PointCurveEquationKind.CircleGap : PointCurveEquationKind.RoundGap,
                PointCurveConstraintKind.LineDistance => PointCurveEquationKind.LineDistance,
                PointCurveConstraintKind.LinearDiameter => PointCurveEquationKind.LinearDiameter,
                PointCurveConstraintKind.Symmetric => PointCurveEquationKind.MirrorMidpoint,
                PointCurveConstraintKind.Midpoint when onSegment => PointCurveEquationKind.SegmentMidpoint,
                _ when onCircle => PointCurveEquationKind.CircleAlong,
                _ => onSegment ? PointCurveEquationKind.SegmentAlong : PointCurveEquationKind.ArcAlong,
            };
            var target = constraint.Kind switch
            {
                PointCurveConstraintKind.OnCurve => 0,
                PointCurveConstraintKind.Midpoint => 0.5,
                _ => constraint.Value,
            };
            var equation = new PointCurveEquation(point, span, center, other, kind, target, Radius: radius,
                Inside: constraint.Kind == PointCurveConstraintKind.RoundDistance && constraint.Inside);
            pointCurveEquations[pointCurveRow++] = equation;
            if (PointCurveRowCount(constraint.Kind) == 2)
                pointCurveEquations[pointCurveRow++] = kind == PointCurveEquationKind.MirrorMidpoint
                    ? equation with { Kind = PointCurveEquationKind.MirrorDirection }
                    : equation with { SecondRow = true };
            AddBlock(ResidualFamily.PointCurve, firstRow, pointCurveRow - firstRow,
                new(SketchConstraintFamily2d.PointCurve, index));
        }

        var curvePairs = new CurvePairEquation[curvePairRows];
        var curvePairRow = 0;
        var continuityEquations = new (ICurveContactEquation Equation, int Index)[(int)continuityRows];
        var continuityRow = 0;
        var ellipseEquations = new EllipseEquation[(int)ellipseRows];
        var ellipseRow = 0;
        for (var index = 0; index < request.EllipseRadii.Length; index++)
        {
            var radius = request.EllipseRadii[index];
            ellipseEquations[ellipseRow] = new(EllipseEquationKind.MinorRadius, BindEllipseRadius(radius.Ellipse, true),
                Target: radius.Value);
            AddBlock(ResidualFamily.Ellipse, ellipseRow++, owner: new(SketchConstraintFamily2d.EllipseRadius, index));
        }

        CoordinateGroups? coincidence = null;
        for (var index = 0; index < request.CurvePairConstraints.Length; index++)
        {
            var relation = request.CurvePairConstraints[index];
            if (relation.Kind == CurvePairConstraintKind.Concentric)
                continue;

            if (UsesContactEquation(relation))
            {
                coincidence ??= CoincidentPoints(request);
                var smooth = relation.Kind == CurvePairConstraintKind.Smooth;
                var point = smooth ? SharedEnd(request, arcs.AsSpan(), relation.First, relation.Second) :
                    FindTangentContact(request, arcs.AsSpan(), relation.First, relation.Second, coincidence);
                ICurveContactEquation equation;
                int count;
                if (point is { } attached)
                {
                    var junction = BindPoint(attached);
                    var firstCurve = BindContactCurve(request, relation.First, attached, junction, coincidence);
                    var secondCurve = BindContactCurve(request, relation.Second, attached, junction, coincidence);
                    equation = new CurveContinuityEquation(firstCurve, secondCurve, junction, ContactColumns(), smooth,
                        cancellationToken);
                    count = smooth ? 3 : 1;
                }
                else
                {
                    var (freeform, target) = IsFreeform(relation.First) ? (relation.First, relation.Second) :
                        (relation.Second, relation.First);
                    var spline = BindContactSpline(request, freeform);
                    if (IsFreeform(target))
                    {
                        equation = new FreeformTangencyEquation(spline, null, null, BindContactSpline(request, target),
                            ContactColumns(), cancellationToken);
                        count = 3;
                    }
                    else
                    {
                        BoundSegment? tangentLine = target.Kind == SketchCurveKind2d.Segment ?
                            BindSegment(segments[target.Index]) : null;
                        BoundRound? round = tangentLine.HasValue ? null : BindRound(target, readsCircleCenter: true);
                        equation = new FreeformTangencyEquation(spline, tangentLine, round, null, ContactColumns(), cancellationToken);
                        count = 2;
                    }
                }
                for (var component = 0; component < count; component++)
                    continuityEquations[continuityRow + component] = (equation, component);
                AddBlock(ResidualFamily.CurveContinuity, continuityRow, count, new(SketchConstraintFamily2d.CurvePair, index));
                continuityRow += count;
                continue;
            }

            if (relation.Kind is CurvePairConstraintKind.EqualEllipseAxes or CurvePairConstraintKind.EqualEllipseMinorRadius)
            {
                var firstEllipse = BindEllipse(relation.First.Index);
                var secondEllipse = BindEllipse(relation.Second.Index);
                var firstRow = ellipseRow;
                if (relation.Kind == CurvePairConstraintKind.EqualEllipseAxes)
                    ellipseEquations[ellipseRow++] = new(EllipseEquationKind.EqualMajor, default,
                        First: firstEllipse, Second: secondEllipse);
                ellipseEquations[ellipseRow++] = new(EllipseEquationKind.EqualMinor, firstEllipse.MinorRadius, secondEllipse.MinorRadius);
                AddBlock(ResidualFamily.Ellipse, firstRow, ellipseRow - firstRow, new(SketchConstraintFamily2d.CurvePair, index));
                continue;
            }

            BoundPoint? contact = null;
            if (relation.Kind == CurvePairConstraintKind.Tangent)
            {
                coincidence ??= CoincidentPoints(request);
                if (FindTangentContact(request, arcs.AsSpan(), relation.First, relation.Second, coincidence) is { } point)
                    contact = BindPoint(point);
            }

            var firstLine = relation.First.Kind == SketchCurveKind2d.Segment;
            var secondLine = relation.Second.Kind == SketchCurveKind2d.Segment;
            var hasLine = firstLine || secondLine;
            var readsCircleCenter = relation.Kind != CurvePairConstraintKind.EqualRadius;
            var first = BindRound(firstLine ? relation.Second : relation.First, readsCircleCenter);
            var second = hasLine ? default : BindRound(relation.Second, readsCircleCenter);
            var line = hasLine ? BindSegment(segments[firstLine ? relation.First.Index : relation.Second.Index]) : default;
            curvePairs[curvePairRow] = new(relation, first, second, line, contact, hasLine);
            AddBlock(ResidualFamily.CurvePair, curvePairRow++, owner: new(SketchConstraintFamily2d.CurvePair, index));
        }

        var patternPoints = new PatternPointEquation[request.PatternPoints.Length];
        for (var index = 0; index < patternPoints.Length; index++)
        {
            var relation = request.PatternPoints[index];
            var (sin, cos) = Math.SinCos(relation.Angle);
            var center = relation.Center >= 0 && relation.Angle != 0
                ? BindPoint(relation.Center) : new BoundPoint(constantZero, constantZero);
            patternPoints[index] = new(BindPoint(relation.Seed), BindPoint(relation.Copy), center, sin, cos, relation.Offset,
                BindPatternDirection(relation.FirstDirection, segments), BindPatternDirection(relation.SecondDirection, segments));
            AddBlock(ResidualFamily.PatternPoint, 2 * index, 2, new(SketchConstraintFamily2d.PatternPoint, index));
        }

        if (redundancy is not null)
        {
            foreach (var relation in redundancy.ExactRelations)
            {
                var firstRow = linearEquations.Count;
                if (relation.Axis is ExactAxis.X or ExactAxis.Position)
                    BindLinearRow(x, relation);
                if (relation.Axis is ExactAxis.Y or ExactAxis.Position)
                    BindLinearRow(y, relation);
                if (relation.Axis == ExactAxis.Radius)
                    BindLinearRow(radiusGroups!, relation);

                AddBlock(ResidualFamily.Linear, firstRow, linearEquations.Count - firstRow, relation.Owner);
            }

            var pose = new double[columns.Count];
            var inspection = redundancy.Inspection;
            if (inspection is { MeasureResidual: true })
            {
                foreach (var block in blocks)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (block.Owner != inspection.Target)
                        continue;

                    var residual = 0d;
                    for (var index = 0; index < block.RowCount; index++)
                        residual = Math.Max(residual, Math.Abs(EvaluateRow(block.Family, block.FirstRow + index, pose, null, 0)));

                    if (block.Family == ResidualFamily.CurvePair)
                        residual = Math.Max(residual, Math.Abs(curvePairs[block.FirstRow].GetSupportingTangencyResidual(pose)));

                    inspection.Residual = residual;
                    break;
                }

                return default;
            }

            blocks.Sort(redundancy.CompareBlocks);
            var analysisComponents = BuildComponents(blocks, columns.Count, cancellationToken, out _);
            LiftArcCenters(arcEquations.AsSpan(0, arcs.Length), dimensions, pose, forRank: true, derivedArcs);
            var localColumns = new int[columns.Count];
            Array.Fill(localColumns, -1);
            foreach (var component in analysisComponents)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var width = component.Columns.Count;
                if (width > MaximumRedundancyCoordinates)
                    continue;

                if (inspection is not null && !component.Blocks.Exists(block => block.Owner == inspection.Target))
                    continue;

                var row = new ComponentJacobian(component, localColumns, 1);
                var basis = new OrderedRowBasis(width, trackOwners: inspection is not null);
                ResidualBlock? target = null;
                foreach (var block in component.Blocks)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (inspection is not null && block.Owner == inspection.Target)
                    {
                        target = block;
                        continue;
                    }

                    var addsRank = false;
                    for (var index = 0; index < block.RowCount; index++)
                    {
                        Array.Clear(row.Matrix);
                        EvaluateRow(block.Family, block.FirstRow + index, pose, row, 0);
                        addsRank |= basis.Add(row.Matrix, block.Owner);
                    }

                    if (inspection is null && !addsRank && block.Owner is { } owner)
                        redundancy.Constraints.Add(owner);
                }

                if (inspection is not null && target is { } selected)
                {
                    var contributors = new HashSet<SketchConstraintRef2d>();
                    var implied = true;
                    for (var index = 0; index < selected.RowCount; index++)
                    {
                        Array.Clear(row.Matrix);
                        EvaluateRow(selected.Family, selected.FirstRow + index, pose, row, 0);
                        if (basis.TryExplain(row.Matrix, contributors))
                            continue;

                        implied = false;
                        break;
                    }

                    if (implied)
                    {
                        var ordered = contributors.ToList();
                        ordered.Sort(redundancy.Compare);
                        inspection.Determining = ordered.ToImmutableArray();
                    }
                }

                row.Release();
            }

            return default;
        }

        var movingPoint = pointMotion is { } motion ? BindPoint(motion.Target.Point) : default;
        var components = BuildComponents(blocks, columns.Count, cancellationToken, out var constants,
            pointMotion.HasValue ? (movingPoint.X.Column, movingPoint.Y.Column) : null);
        var failed = exactConflict;
        foreach (var block in constants)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!block.ReadsExactConflict)
                failed |= ReportBlockFailure(block, []);
        }

        var weights = GetCurveDampingWeights(request, x, y, columns, hasLineSymmetry);
        var rankColumns = new int[columns.Count];
        Array.Fill(rankColumns, -1);
        var variables = new double[columns.Count];
        double[]? preferredPose = null;
        if (pointMotion is null)
        {
            NudgeSegmentAngles(segmentEquations, variables);
            LiftArcCenters(arcEquations.AsSpan(0, arcs.Length), dimensions, variables, forRank: false, derivedArcs);
        }

        foreach (var component in components)
        {
            cancellationToken.ThrowIfCancellationRequested();
            // A representative of an inconsistent exact group is arbitrary. Keep its
            // residuals and any solve that depends on them out of the diagnostics.
            if (component.ReadsExactConflict)
                continue;

            if (component.Columns.Count > MaximumNonlinearCoordinates || component.RowCount > MaximumNonlinearRows)
            {
                diagnostics.ExceededBudget = true;
                failed = true;
            }
            else if (!SolveComponent(component))
            {
                failed = true;
                foreach (var block in component.Blocks)
                    ReportBlockFailure(block, variables);
            }
        }

        if (failed)
            return default;

        var rankPose = variables;
        if (!dimensions.IsEmpty)
        {
            var lifted = (double[])variables.Clone();
            if (LiftArcCenters(arcEquations.AsSpan(0, arcs.Length), dimensions, lifted, forRank: true, derivedArcs))
                rankPose = lifted;
        }

        var determinedColumns = new bool[columns.Count];
        double[]? nearbyPose = null;
        foreach (var component in components)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!reportSparseRank && (component.Columns.Count > MaximumDenseCoordinates || component.RowCount > MaximumDenseRows))
                continue;
            var jacobian = new ComponentJacobian(component, rankColumns, component.RowCount, allowSparse: true);
            Evaluate(component.Blocks, rankPose, null, jacobian);
            if (AnalyzeComponentJacobian(jacobian, cancellationToken) is not { } analysis)
            {
                jacobian.Release();
                diagnostics.ExceededBudget = true;
                return default;
            }
            rank += analysis.Rank;
            var nearby = AnalyzeNearby(component, rankPose, jacobian, analysis);
            for (var index = 0; index < component.Columns.Count; index++)
                determinedColumns[component.Columns[index]] = analysis.Determined[index] && (nearby is null || nearby[index]);

            jacobian.Release();
        }

        foreach (var (coordinate, column) in columns)
            if (determinedColumns[column])
                (determinedVariables ??= []).Add(coordinate);

        var pointCount = points.Length;
        var solution = ImmutableArray.CreateBuilder<SketchPoint2d>(pointCount);
        for (var index = 0; index < pointCount; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var px = Bind(x, index, false).At(variables);
            var py = Bind(y, index, false).At(variables);
            if (!IsCoordinateValid(px) || !IsCoordinateValid(py))
                return default;

            solution.Add(points[index].IsFixed ? points[index] : new(new(px, py)));
        }

        if (radiusMinimums.ContainsValue(0))
        {
            var circleSolution = ImmutableArray.CreateBuilder<SketchCircle2d>(circles.Length);
            for (var index = 0; index < circles.Length; index++)
            {
                var radius = BindRadius(index, addColumn: false).At(variables);
                circleSolution.Add(circles[index] with { Radius = Math.Max(ResidualTolerance, radius) });
            }

            solvedCircles = circleSolution.MoveToImmutable();
        }

        if (!ellipses.IsEmpty)
        {
            var ellipseSolution = ImmutableArray.CreateBuilder<SketchEllipse2d>(ellipses.Length);
            for (var index = 0; index < ellipses.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var radius = BindEllipseRadius(index, false).At(variables);
                ellipseSolution.Add(ellipses[index] with { MinorRadius = Math.Max(ResidualTolerance, radius) });
            }

            solvedEllipses = ellipseSolution.MoveToImmutable();
        }

        return solution.MoveToImmutable();

        bool[]? AnalyzeNearby(ResidualComponent component, double[] at, ComponentJacobian jacobian, JacobianAnalysis analysis)
        {
            if (analysis.Rank == component.Columns.Count || !Array.Exists(analysis.Determined, static value => value))
                return null;

            var direction = analysis.MixFreeDirections(jacobian.Dense);
            var peak = 0d;
            var size = 1d;
            for (var index = 0; index < direction.Length; index++)
            {
                var coordinate = coordinates[component.Columns[index]];
                peak = Math.Max(peak, Math.Abs(direction[index] * coordinate.Scale));
                size = Math.Max(size, Math.Abs(coordinate.At(at)));
            }

            if (!(peak > 0) || !double.IsFinite(peak))
                return null;

            nearbyPose ??= new double[variables.Length];
            var candidate = nearbyPose;
            var step = 1e-4 * size / peak;
            for (var index = 0; index < direction.Length; index++)
            {
                var column = component.Columns[index];
                candidate[column] = at[column] + step * direction[index];
            }

            var errors = new double[component.RowCount];
            // Probe back onto the same constraint manifold without changing published positions.
            for (var attempt = 0; attempt < 8; attempt++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var column in component.Columns)
                {
                    var coordinate = coordinates[column];
                    var value = coordinate.At(candidate);
                    if (!IsCoordinateValid(value) ||
                        (radiusMinimums.TryGetValue(coordinate.Column, out var minimum) && value < minimum))
                        return null;
                }

                var cost = Evaluate(component.Blocks, candidate, errors, jacobian);
                if (!double.IsFinite(cost))
                    return null;

                if (Array.TrueForAll(errors, static residual => Math.Abs(residual) <= ResidualTolerance))
                {
                    if (component.Blocks.Any(block => BlockHasInvalidGeometry(block, candidate)))
                        return null;

                    var nearby = AnalyzeComponentJacobian(jacobian, cancellationToken);
                    return nearby is { } found && found.Rank == analysis.Rank ? found.Determined : null;
                }

                var damping = Math.Max(1e-24, jacobian.LargestNormalDiagonal() * 1e-12);
                if (jacobian.DampedMove(errors, damping, null, cancellationToken, sparseEditWork?.DenseRecovery) is not { } move)
                    return null;
                for (var index = 0; index < move.Length; index++)
                    candidate[component.Columns[index]] += move[index];
            }

            return null;
        }

        bool SolveComponent(ResidualComponent component)
        {
            var componentWeights = weights is null ? null : component.Columns.Select(column => weights[column]).ToArray();
            var pairRows = component.Blocks.Where(block => block.Family == ResidualFamily.CurvePair).ToArray();
            var checkpoint = new double[component.Columns.Count];
            if (pairRows.Length != 0)
                Save(checkpoint);

            var residuals = new double[component.RowCount];
            var jacobian = new ComponentJacobian(component, rankColumns, component.RowCount, allowSparse: true);
            var solved = Iterate(residuals, jacobian, []) && GeometryIsValid();
            if (!solved && !jacobian.ExceededStepBudget && pairRows.Length != 0)
            {
                var stalled = new double[component.Columns.Count];
                Save(stalled);
                var stalledCost = Evaluate(component.Blocks, variables, null, null);
                Restore(checkpoint);
                var seeded = SeedRoundSeparations();
                solved = seeded && Iterate(residuals, jacobian, []) && GeometryIsValid();
                if (!solved && (!seeded || !(Evaluate(component.Blocks, variables, null, null) < stalledCost)))
                    Restore(stalled);
            }

            if (solved && pointMotion is { } requested && movingPoint.CanMove)
            {
                var targetX = jacobian.LocalColumn(movingPoint.X.Column);
                var targetY = jacobian.LocalColumn(movingPoint.Y.Column);
                if (targetX >= 0 || targetY >= 0)
                    ImprovePointPosition(requested, targetX, targetY);
            }

            jacobian.Release();
            diagnostics.ExceededBudget |= jacobian.ExceededStepBudget || (!solved && jacobian.ExceededRecoveryBudget);
            if (!solved || !CoordinatesAreValid(variables))
                return false;

            var symmetryRows = component.Blocks.Where(block => block.Family == ResidualFamily.Segment &&
                segmentEquations[block.FirstRow].Kind == SegmentEquationKind.SymmetricStart);
            if (pointMotion is null && hasLineSymmetry && symmetryRows.Any())
            {
                preferredPose ??= new double[variables.Length];
                foreach (var column in component.Columns)
                    preferredPose[column] = variables[column];

                var holds = SeedSymmetryLengths(symmetryRows.Select(block => segmentEquations[block.FirstRow]),
                    variables, preferredPose).ToArray();
                if (holds.Length != 0)
                {
                    Save(checkpoint);
                    foreach (var column in component.Columns)
                        variables[column] = preferredPose[column];

                    var withHolds = new double[residuals.Length + holds.Length];
                    var preferredJacobian = new ComponentJacobian(component, rankColumns, withHolds.Length, allowSparse: true, holds);
                    if (!Iterate(withHolds, preferredJacobian, holds) || !GeometryIsValid() || !CoordinatesAreValid(variables))
                        Restore(checkpoint);

                    preferredJacobian.Release();
                }
            }

            return true;

            void ImprovePointPosition(FeasiblePointMotion requested, int targetX, int targetY)
            {
                const int MaximumTangentSteps = 96;
                const int MaximumCorrections = 128;
                var branches = SelectMovingBranches(requested.Branches, MovesPoint, MovesRadius);
                var directions = distanceDirections ?? ImmutableDictionary<SketchConstraintRef2d, Vector2d>.Empty;
                Func<int, Point2d> pointAt = PointAt;
                Func<SketchCurveRef2d, double> radiusAt = RadiusAt;
                var source = new double[component.Columns.Count];
                var remainingCorrections = MaximumCorrections;
                for (var iteration = 0; iteration < MaximumTangentSteps && remainingCorrections > 0; iteration++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var error = requested.Target.Position.OffsetFrom(movingPoint.At(variables));
                    if (error.Length <= 1e-7)
                        return;

                    Save(source);
                    Evaluate(component.Blocks, variables, null, jacobian);
                    var basis = BuildMotionBasis(jacobian, cancellationToken);
                    Vector2d PointDerivative(double[] direction) => new(
                        targetX < 0 ? 0 : movingPoint.X.Scale * direction[targetX],
                        targetY < 0 ? 0 : movingPoint.Y.Scale * direction[targetY]);

                    var step = MotionTowardsTarget(basis, PointDerivative, error);
                    if (TryDirection(step, 8))
                        continue;

                    // At the antipode of a circular locus, first-order motion can be
                    // orthogonal to the target error even though a finite step helps.
                    var improves = basis.OrderByDescending(direction => PointDerivative(direction).LengthSquared)
                        .Take(2).Where(direction => PointDerivative(direction).LengthSquared > 1e-16)
                        .Any(direction => TryDirection(direction, 1, probe: true) ||
                            TryDirection(direction, 1, probe: true, sign: -1));
                    if (!improves)
                        return;

                    bool TryDirection(double[] direction, int attempts, bool probe = false, int sign = 1)
                    {
                        var length = Math.Sqrt(direction.Sum(value => value * value));
                        if (!(length >= 1e-12) || !double.IsFinite(length))
                            return false;

                        var scale = sign * (probe ? requested.MaximumStep / length : Math.Min(1, requested.MaximumStep / length));
                        for (var attempt = 0; attempt < attempts && remainingCorrections > 0; attempt++, scale *= 0.5)
                        {
                            remainingCorrections--;
                            for (var index = 0; index < direction.Length; index++)
                                variables[component.Columns[index]] = source[index] + scale * direction[index];

                            if (RadiiAreValid() && CoordinatesAreValid(variables) && Iterate(residuals, jacobian, [], maximumIterations: 16) &&
                                GeometryIsValid() && CoordinatesAreValid(variables) &&
                                requested.Target.Position.OffsetFrom(movingPoint.At(variables)).LengthSquared <
                                    error.LengthSquared - 1e-14 * Math.Max(1, error.LengthSquared) &&
                                !EnumerateFoldedBranches(branches, directions, pointAt, radiusAt, requireLineDirection: true).Any())
                                return true;

                            Restore(source);
                        }

                        return false;
                    }
                }

                bool MovesPoint(int index) => jacobian.LocalColumn(Bind(x, index, false).Column) >= 0 ||
                    jacobian.LocalColumn(Bind(y, index, false).Column) >= 0;

                bool MovesRadius(SketchCurveRef2d curve)
                {
                    if (curve.Kind == SketchCurveKind2d.Circle)
                        return jacobian.LocalColumn(BindRadius(curve.Index, addColumn: false).Column) >= 0;

                    var arc = arcs[curve.Index];
                    return MovesPoint(arc.Center) || MovesPoint(arc.Start);
                }

                Point2d PointAt(int index) => new(Bind(x, index, false).At(variables), Bind(y, index, false).At(variables));

                double RadiusAt(SketchCurveRef2d curve)
                {
                    if (curve.Kind == SketchCurveKind2d.Circle)
                        return Math.Max(ResidualTolerance, BindRadius(curve.Index, addColumn: false).At(variables));

                    var arc = arcs[curve.Index];
                    return PointAt(arc.Start).DistanceTo(PointAt(arc.Center));
                }
            }

            bool Iterate(double[] errors, ComponentJacobian slopes, PreferredSegmentLength[] holds,
                int maximumIterations = MaximumNonlinearIterations)
            {
                var previous = new double[component.Columns.Count];
                var damping = 1e-3;
                for (var iteration = 0; iteration <= maximumIterations; iteration++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var cost = Cost(errors, slopes);
                    if (Array.TrueForAll(errors, residual => Math.Abs(residual) <= ResidualTolerance))
                        return true;

                    if (iteration == maximumIterations)
                        break;

                    if (slopes.SparseRows is not null && sparseEditWork is not null && !sparseEditWork.TrySpend(slopes.ColumnCount))
                    {
                        diagnostics.ExceededBudget = true;
                        return false;
                    }
                    if (slopes.DampedMove(errors, damping, componentWeights, cancellationToken, sparseEditWork?.DenseRecovery) is not { } step)
                    {
                        if (slopes.ExceededStepBudget)
                            return false;
                        damping *= 10;
                        continue;
                    }
                    Save(previous);
                    for (var index = 0; index < step.Length; index++)
                        variables[component.Columns[index]] += step[index];

                    if (RadiiAreValid() && Cost(null, null) < cost)
                    {
                        damping = Math.Max(1e-12, damping / 3);
                    }
                    else
                    {
                        Restore(previous);
                        damping *= 10;
                    }
                }

                return false;

                double Cost(double[]? measured, ComponentJacobian? derivatives)
                {
                    var cost = Evaluate(component.Blocks, variables, measured, derivatives);
                    for (var index = 0; index < holds.Length; index++)
                    {
                        var row = component.RowCount + index;
                        var residual = holds[index].Evaluate(variables, derivatives, row);
                        if (measured is not null)
                            measured[row] = residual;
                        cost += residual * residual;
                    }

                    return cost;
                }
            }

            bool SeedRoundSeparations()
            {
                var seeded = false;
                var hasCollapsedRoundPair = false;
                var before = new double[component.Columns.Count];
                foreach (var block in pairRows)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var pair = curvePairs[block.FirstRow];
                    if (!pair.TryGetCoincidentCenterSeparations(variables, out var positive, out var negative))
                    {
                        if (!pair.TryGetCoincidentCenterDistance(variables, out var radius))
                            continue;

                        hasCollapsedRoundPair = true;
                        var (moving, anchor) = pair.First.Center.CanMove ? (pair.First.Center, pair.Second.Center) :
                            (pair.Second.Center, pair.First.Center);
                        if (anchor.CanMove || moving.X.Column < 0 || moving.Y.Column < 0)
                            continue;

                        Save(before);
                        var origin = anchor.At(variables);
                        var initial = moving.At(variables).OffsetFrom(origin);
                        var initialCost = Cost();
                        var candidates = FindRoundCenterCandidates(component.Blocks, variables, moving, origin, radius,
                            equations, pointCurveEquations, curvePairs, cancellationToken);
                        if (candidates.Count == 0)
                            continue;

                        var bestCost = double.PositiveInfinity;
                        var secondCost = double.PositiveInfinity;
                        var bestOffset = default(Vector2d);
                        foreach (var candidate in candidates)
                        {
                            var offset = candidate - initial;
                            moving.Offset(variables, offset);
                            var cost = Cost();
                            Restore(before);
                            if (cost < bestCost)
                            {
                                secondCost = bestCost;
                                bestCost = cost;
                                bestOffset = offset;
                            }
                            else
                                secondCost = Math.Min(secondCost, cost);
                        }

                        if (IsClearlyBetter(bestCost, Math.Min(secondCost, initialCost)))
                        {
                            moving.Offset(variables, bestOffset);
                            seeded = true;
                        }

                        continue;
                    }

                    Save(before);
                    var plus = SeedCost(positive);
                    var minus = SeedCost(negative);
                    var best = Math.Min(plus, minus);
                    var worst = Math.Max(plus, minus);
                    if (!IsClearlyBetter(best, worst))
                        continue;

                    pair.ShiftCenters(variables, plus < minus ? positive : negative);
                    seeded = true;

                    double SeedCost(Vector2d shift)
                    {
                        pair.ShiftCenters(variables, shift);
                        var cost = Cost();
                        Restore(before);
                        return cost;
                    }
                }

                if (seeded || !hasCollapsedRoundPair)
                    return seeded;

                Save(before);
                var originalCost = Cost();
                if (PlaceRoundAnchors(component, variables, equations, pointCurveEquations, curvePairs, cancellationToken) &&
                    IsClearlyBetter(Cost(), originalCost))
                    return true;

                Restore(before);
                return false;

                double Cost() => CoordinatesAreValid(variables)
                    ? Evaluate(component.Blocks, variables, null, null)
                    : double.PositiveInfinity;

                static bool IsClearlyBetter(double best, double other) =>
                    other - best > ResidualTolerance * Math.Max(1, best);
            }

            bool GeometryIsValid()
            {
                foreach (var block in component.Blocks)
                    if (BlockHasInvalidGeometry(block, variables))
                        return false;

                return true;
            }

            bool CoordinatesAreValid(double[] pose)
            {
                foreach (var column in component.Columns)
                    if (!IsCoordinateValid(coordinates[column].At(pose)))
                        return false;

                return true;
            }

            // Taking the magnitude of a negative solved radius would change the measured gap.
            bool RadiiAreValid()
            {
                foreach (var column in component.Columns)
                {
                    if (radiusMinimums.TryGetValue(column, out var minimum) &&
                        !(coordinates[column].At(variables) >= minimum && coordinates[column].At(variables) <= MaximumCoordinate))
                        return false;
                }

                return true;
            }

            void Save(double[] snapshot)
            {
                for (var index = 0; index < snapshot.Length; index++)
                    snapshot[index] = variables[component.Columns[index]];
            }

            void Restore(double[] snapshot)
            {
                for (var index = 0; index < snapshot.Length; index++)
                    variables[component.Columns[index]] = snapshot[index];
            }
        }

        bool ReportBlockFailure(ResidualBlock block, double[] values)
        {
            var violated = BlockHasInvalidGeometry(block, values);
            for (var index = 0; index < block.RowCount; index++)
            {
                var residual = EvaluateRow(block.Family, block.FirstRow + index, values, null, 0);
                if (!(Math.Abs(residual) <= ResidualTolerance))
                {
                    violated = true;
                    break;
                }
            }

            if (violated && block.Owner is { } owner)
                diagnostics.Add(owner);

            return violated;
        }

        bool BlockHasInvalidGeometry(ResidualBlock block, double[] values) => block.Family switch
        {
            ResidualFamily.Segment => segmentEquations[block.FirstRow].HasCollapsedAngleOperand(values),
            ResidualFamily.CurvePair => curvePairs[block.FirstRow].HasInvalidTangency(values),
            _ => false,
        };

        double Evaluate(List<ResidualBlock> active, double[] values, double[]? residuals, ComponentJacobian? jacobian)
        {
            if (jacobian is not null)
                jacobian.Clear();

            var cost = 0d;
            var row = 0;
            foreach (var block in active)
            {
                for (var index = 0; index < block.RowCount; index++)
                {
                    var residual = EvaluateRow(block.Family, block.FirstRow + index, values, jacobian, row);
                    if (residuals is not null)
                        residuals[row] = residual;
                    cost += residual * residual;
                    row++;
                }
            }

            return cost;
        }

        double EvaluateRow(ResidualFamily family, int index, double[] values, ComponentJacobian? jacobian, int row) =>
            family switch
            {
                ResidualFamily.Distance => equations[index].Evaluate(values, jacobian, row),
                ResidualFamily.Arc => arcEquations[index].Evaluate(values, jacobian, row),
                ResidualFamily.Ellipse => ellipseEquations[index].Evaluate(values, jacobian, row),
                ResidualFamily.Segment => segmentEquations[index].Evaluate(values, jacobian, row),
                ResidualFamily.PointCurve => pointCurveEquations[index].Evaluate(values, jacobian, row),
                ResidualFamily.CurvePair => curvePairs[index].Evaluate(values, jacobian, row),
                ResidualFamily.CurveContinuity => continuityEquations[index].Equation.Evaluate(values, jacobian, row,
                    continuityEquations[index].Index),
                ResidualFamily.PatternPoint => patternPoints[index / 2].Evaluate(values, jacobian, row, index % 2),
                _ => linearEquations[index].Evaluate(values, jacobian, row),
            };

        void BindLinearRow(CoordinateGroups axis, ExactRelation relation)
        {
            var first = Bind(axis, relation.First, true);
            var second = relation.Second < 0 ? constantZero : Bind(axis, relation.Second, true);
            linearEquations.Add(new(first, second, relation.Value, relation.Scale));
        }

        void AddBlock(ResidualFamily family, int firstRow, int rowCount = 1, SketchConstraintRef2d? owner = null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var support = operands.Distinct().ToArray();
            blocks.Add(new(family, firstRow, rowCount, support, owner, readsExactConflict));
            operands.Clear();
            readsExactConflict = false;
        }

        SolveCoordinate BindRadius(int circle, bool addColumn)
        {
            var bound = Bind(radiusGroups!, circle, addColumn);
            if (bound.Column < 0)
                return new(-1, circles[circle].Radius, 0);

            if (addColumn)
                radiusMinimums[bound.Column] = 0;

            return bound;
        }

        BoundSegment BindSegment(SketchSegment2d segment) => new(BindPoint(segment.Start), BindPoint(segment.End));

        PatternDirectionEquation? BindPatternDirection(SketchPatternDirection2d? reference, ReadOnlySpan<SketchSegment2d> lines) =>
            reference is { } direction && direction.Offset != default
                ? new(BindSegment(lines[direction.Segment]), direction.Offset) : null;

        BoundPoint BindPoint(int point) => new(Bind(x, point, true), Bind(y, point, true));

        SolveCoordinate[] ContactColumns() => operands.Distinct().Select(column => coordinates[column]).ToArray();

        BoundContactCurve BindContactCurve(SketchSolveRequest2d geometry, SketchCurveRef2d curve, int point, BoundPoint contact,
            CoordinateGroups coincidence)
        {
            var ends = CurveEnds(geometry, arcs.AsSpan(), curve);
            var root = coincidence.GetCoordinate(point).Root;
            bool? atEnd = ends.Length < 2 ? null :
                coincidence.GetCoordinate(ends[0]).Root == root ? false :
                coincidence.GetCoordinate(ends[1]).Root == root ? true : null;
            switch (curve.Kind)
            {
                case SketchCurveKind2d.Segment:
                    var line = BindSegment(geometry.Segments[curve.Index]);
                    return new(values => new CurveDerivatives3d(default, Spatial(line.Direction(values)), default),
                        [line.Start, line.End]);
                case SketchCurveKind2d.Circle:
                case SketchCurveKind2d.Arc:
                    var round = BindRound(curve, readsCircleCenter: true);
                    return new(values => RoundContactJet(round, contact, values), [round.Center]);
                case SketchCurveKind2d.Ellipse:
                    var ellipse = BindEllipse(curve.Index);
                    return new(values => EllipseContactJet(ellipse, contact, values), [ellipse.Center, ellipse.AxisEnd]);
                default:
                    var spline = BindContactSpline(geometry, curve);
                    return new(values =>
                    {
                        var origin = spline.Points[0].At(values);
                        var support = spline.Build(values, origin);
                        return support is null ? null : SplineContactJet(support, contact.At(values).OffsetFrom(origin), atEnd);
                    }, spline.Points);
            }
        }

        BoundContactSpline BindContactSpline(SketchSolveRequest2d geometry, SketchCurveRef2d curve)
        {
            switch (curve.Kind)
            {
                case SketchCurveKind2d.Ellipse:
                    var ellipse = BindEllipse(curve.Index);
                    return new((values, origin) => BuildContactEllipse(ellipse, values, origin), [ellipse.Center, ellipse.AxisEnd]);
                case SketchCurveKind2d.Conic:
                    var conic = geometry.Conics[curve.Index];
                    var start = BindPoint(conic.Start);
                    var apex = BindPoint(conic.Apex);
                    var end = BindPoint(conic.End);
                    var weight = SketchConicGeometry.Weight(conic.Rho);
                    return new((values, origin) => SketchConicGeometry.Create(apex.At(values).OffsetFrom(start.At(values)),
                        end.At(values).OffsetFrom(start.At(values)), weight, start.At(values).OffsetFrom(origin)), [start, apex, end]);
                case SketchCurveKind2d.ControlSpline:
                    var binding = geometry.ControlSplines[curve.Index];
                    var controls = BindPoints(binding.Points.AsSpan());
                    return new((values, origin) => BuildBoundControlSpline(binding, controls, values, origin), controls);
                case SketchCurveKind2d.FitSpline:
                    var fit = geometry.FitSplines[curve.Index];
                    var sites = BindPoints(fit.Points.AsSpan());
                    var handles = BindPoints(fit.TangentHandles.AsSpan());
                    return new((values, origin) => BuildBoundFitSpline(sites, handles, fit.IsPeriodic, values, origin).Curve,
                        [.. sites, .. handles]);
                default:
                    throw new ArgumentOutOfRangeException(nameof(curve));
            }
        }

        BoundPoint[] BindPoints(ReadOnlySpan<int> indices)
        {
            var result = new BoundPoint[indices.Length];
            for (var index = 0; index < result.Length; index++)
                result[index] = BindPoint(indices[index]);
            return result;
        }

        BoundEllipse BindEllipse(int index)
        {
            var ellipse = ellipses[index];
            return new(BindPoint(ellipse.Center), BindPoint(ellipse.MajorAxisEnd), BindEllipseRadius(index, true));
        }

        SolveCoordinate BindEllipseRadius(int index, bool addColumn)
        {
            var radius = Bind(ellipseRadii, index, addColumn);
            if (addColumn && radius.Column >= 0)
                radiusMinimums[radius.Column] = ResidualTolerance;

            return radius;
        }

        BoundRound BindRound(SketchCurveRef2d curve, bool readsCircleCenter)
        {
            if (curve.Kind == SketchCurveKind2d.Circle)
            {
                var center = readsCircleCenter ? BindPoint(circles[curve.Index].Center) : default;
                return new(center, default, BindRadius(curve.Index, addColumn: true), true);
            }

            var arc = arcs[curve.Index];
            return new(BindPoint(arc.Center), BindPoint(arc.Start), default, false, drivenArcRadii[curve.Index]);
        }

        SolveCoordinate Bind(CoordinateGroups axis, int point, bool addColumn)
        {
            if (exactConflict && addColumn && axis.IsInconsistent(point))
                readsExactConflict = true;

            var (root, initial, count) = axis.GetCoordinate(point);
            if (count == 0)
                return new(-1, initial, 0);

            var key = (axis, root);
            if (!columns.TryGetValue(key, out var column))
            {
                if (!addColumn)
                    return new(-1, initial, 0);

                column = columns.Count;
                columns.Add(key, column);
                // A step of this size per member gives unit Euclidean displacement for the group.
                coordinates.Add(new(column, initial, 1 / Math.Sqrt(count)));
            }

            if (addColumn)
                operands.Add(column);
            return coordinates[column];
        }
    }

    private static double[] DenseDampedStep(double[,] jacobian, double[] residuals, double damping, double[]? weights,
        CancellationToken cancellationToken)
    {
        var columns = jacobian.GetLength(1);
        var normal = new double[columns, columns];
        var right = new double[columns];
        for (var column = 0; column < columns; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var row = 0; row < residuals.Length; row++)
            {
                var slope = jacobian[row, column];
                if (slope == 0)
                    continue;

                right[column] -= slope * residuals[row];
                for (var other = 0; other < columns; other++)
                    normal[column, other] += slope * jacobian[row, other];
            }

            normal[column, column] += damping * (weights?[column] ?? 1);
        }

        Eliminate(normal, right, cancellationToken);
        return right;
    }

    private static void Eliminate(double[,] matrix, double[] right, CancellationToken cancellationToken = default)
    {
        var rows = matrix.GetLength(0);
        var columns = matrix.GetLength(1);
        var rank = 0;
        for (var column = 0; column < columns && rank < rows; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pivot = rank;
            for (var row = rank + 1; row < rows; row++)
                if (Math.Abs(matrix[row, column]) > Math.Abs(matrix[pivot, column]))
                    pivot = row;

            if (matrix[pivot, column] == 0)
                continue;

            for (var index = column; index < columns; index++)
                (matrix[rank, index], matrix[pivot, index]) = (matrix[pivot, index], matrix[rank, index]);
            (right[rank], right[pivot]) = (right[pivot], right[rank]);

            var diagonal = matrix[rank, column];
            for (var index = column; index < columns; index++)
                matrix[rank, index] /= diagonal;
            right[rank] /= diagonal;

            for (var row = 0; row < rows; row++)
            {
                if (row == rank)
                    continue;

                var factor = matrix[row, column];
                if (factor == 0)
                    continue;
                for (var index = column; index < columns; index++)
                    matrix[row, index] -= factor * matrix[rank, index];
                right[row] -= factor * right[rank];
            }

            rank++;
        }
    }

    private readonly record struct DistanceRelation(PointConstraint2d Constraint, bool OpensCollapsed, SketchConstraintRef2d Owner);

    private readonly record struct DistanceEquation(SolveCoordinate FirstX, SolveCoordinate FirstY,
        SolveCoordinate SecondX, SolveCoordinate SecondY, PointConstraintKind Kind, double Value, bool OpensCollapsed,
        Vector2d Opening)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            var x = SecondX.At(values) - FirstX.At(values);
            var y = SecondY.At(values) - FirstY.At(values);
            var length = Kind switch
            {
                PointConstraintKind.DistanceX => Math.Abs(x),
                PointConstraintKind.DistanceY => Math.Abs(y),
                _ => double.Hypot(x, y),
            };
            if (jacobian is not null)
            {
                // SolidCraft opens collapsed point distances along a seed direction.
                var (dx, dy) = Kind switch
                {
                    PointConstraintKind.DistanceX => (x < 0 || (x == 0 && Opening.X < 0) ? -1d : 1d, 0d),
                    PointConstraintKind.DistanceY => (0d, y < 0 || (y == 0 && Opening.Y < 0) ? -1d : 1d),
                    _ when length > 0 => (x / length, y / length),
                    _ when Opening != default => (Opening.X, Opening.Y),
                    _ => OpensCollapsed ? (0.6, 0.8) : (0d, 0d),
                };
                FirstX.AddDerivative(jacobian, row, -dx);
                FirstY.AddDerivative(jacobian, row, -dy);
                SecondX.AddDerivative(jacobian, row, dx);
                SecondY.AddDerivative(jacobian, row, dy);
            }

            return length - Value;
        }
    }

    private readonly record struct BoundPoint(SolveCoordinate X, SolveCoordinate Y)
    {
        public bool CanMove => X.Column >= 0 || Y.Column >= 0;

        public Point2d Initial => new(X.Initial, Y.Initial);

        public Point2d At(double[] variables) => new(X.At(variables), Y.At(variables));

        public void AddDerivative(ComponentJacobian jacobian, int row, Vector2d gradient)
        {
            X.AddDerivative(jacobian, row, gradient.X);
            Y.AddDerivative(jacobian, row, gradient.Y);
        }

        public void Offset(double[] variables, Vector2d offset)
        {
            X.Offset(variables, offset.X);
            Y.Offset(variables, offset.Y);
        }
    }

    private readonly record struct SolveCoordinate(int Column, double Initial, double Scale)
    {
        public double At(double[] variables) => Column < 0 ? Initial : Initial + Scale * variables[Column];

        public void Offset(double[] variables, double change)
        {
            if (Column >= 0)
                variables[Column] += change / Scale;
        }

        public void AddDerivative(ComponentJacobian jacobian, int row, double derivative)
        {
            if (Column >= 0 && derivative != 0)
                jacobian.Add(row, Column, Scale * derivative);
        }
    }
}
