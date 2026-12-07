namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static void ValidatePointCurveConstraints(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        const string Parameter = nameof(SketchSolveRequest2d.PointCurveConstraints);
        foreach (var constraint in request.PointCurveConstraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)constraint.Point >= (uint)request.Points.Length)
                throw new ArgumentOutOfRangeException(Parameter, "A constraint refers to an unknown point.");

            var curve = constraint.Curve;
            var onSegment = curve.Kind == SketchCurveKind2d.Segment && (uint)curve.Index < (uint)request.Segments.Length;
            var onArc = curve.Kind == SketchCurveKind2d.Arc && (uint)curve.Index < (uint)request.Arcs.Length;
            var onCircle = curve.Kind == SketchCurveKind2d.Circle && (uint)curve.Index < (uint)request.Circles.Length;
            var onConic = curve.Kind == SketchCurveKind2d.Conic && (uint)curve.Index < (uint)request.Conics.Length;
            var onEllipse = curve.Kind == SketchCurveKind2d.Ellipse && (uint)curve.Index < (uint)request.Ellipses.Length;
            var onSpline = curve.Kind == SketchCurveKind2d.ControlSpline && (uint)curve.Index < (uint)request.ControlSplines.Length;
            var onFit = curve.Kind == SketchCurveKind2d.FitSpline && (uint)curve.Index < (uint)request.FitSplines.Length;
            if (!onSegment && !onArc && !onCircle && !onConic && !onEllipse && !onSpline && !onFit)
                throw new ArgumentOutOfRangeException(Parameter, "A constraint refers to an unknown curve.");

            switch (constraint.Kind)
            {
                case PointCurveConstraintKind.OnCurve:
                    break;
                case PointCurveConstraintKind.Midpoint:
                    if (!onSegment && !onArc)
                        throw new ArgumentOutOfRangeException(Parameter, "A midpoint needs a segment or an arc.");

                    break;
                case PointCurveConstraintKind.PointAlong:
                    if (!(constraint.Value >= 0 && constraint.Value <= 1))
                        throw new ArgumentOutOfRangeException(Parameter, "A fraction must be from zero through one.");

                    var usesPoint = curve.Kind switch
                    {
                        SketchCurveKind2d.Segment => request.Segments[curve.Index].Start == constraint.Point ||
                            request.Segments[curve.Index].End == constraint.Point,
                        SketchCurveKind2d.Arc => request.Arcs[curve.Index].Center == constraint.Point ||
                            request.Arcs[curve.Index].Start == constraint.Point || request.Arcs[curve.Index].End == constraint.Point,
                        SketchCurveKind2d.Conic => request.Conics[curve.Index].UsesPoint(constraint.Point),
                        SketchCurveKind2d.Ellipse => request.Ellipses[curve.Index].Center == constraint.Point ||
                            request.Ellipses[curve.Index].MajorAxisEnd == constraint.Point,
                        SketchCurveKind2d.ControlSpline => request.ControlSplines[curve.Index].Points.Contains(constraint.Point),
                        SketchCurveKind2d.FitSpline => request.FitSplines[curve.Index].UsesPoint(constraint.Point),
                        _ => request.Circles[curve.Index].Center == constraint.Point,
                    };
                    if (usesPoint)
                        throw new ArgumentOutOfRangeException(Parameter, "A fraction cannot constrain one of the curve's own points.");

                    break;
                case PointCurveConstraintKind.LineDistance:
                case PointCurveConstraintKind.LinearDiameter:
                    if (!onSegment || !(constraint.Value >= 0 && constraint.Value <= MaximumCoordinate))
                        throw new ArgumentOutOfRangeException(Parameter, "This dimension needs a segment and an admissible distance.");

                    break;
                case PointCurveConstraintKind.RoundDistance:
                    if ((!onArc && !onCircle) || !(constraint.Value >= 0 && constraint.Value <= MaximumCoordinate))
                        throw new ArgumentOutOfRangeException(Parameter, "This dimension needs a circle or an arc and an admissible distance.");

                    break;
                case PointCurveConstraintKind.Symmetric:
                    if (!onSegment || (uint)constraint.OtherPoint >= (uint)request.Points.Length)
                        throw new ArgumentOutOfRangeException(Parameter, "Symmetry needs a segment and two points.");

                    break;
                default:
                    throw new ArgumentOutOfRangeException(Parameter, "The point and curve relation kind is unsupported.");
            }
        }
    }

    private static double[]? GetCurveDampingWeights(SketchSolveRequest2d request, CoordinateGroups x, CoordinateGroups y,
        Dictionary<(CoordinateGroups Axis, int Root), int> columns, bool hasLineSymmetry)
    {
        if (request.PointCurveConstraints.IsEmpty && !hasLineSymmetry)
            return null;

        var perPoint = new double[request.Points.Length];
        Array.Fill(perPoint, 1d);
        foreach (var constraint in request.PointCurveConstraints)
        {
            if (constraint.Kind is PointCurveConstraintKind.OnCurve or PointCurveConstraintKind.PointAlong or
                PointCurveConstraintKind.Midpoint)
                perPoint[constraint.Point] = 0.01;
        }

        foreach (var constraint in request.PointCurveConstraints)
        {
            if (constraint.Kind != PointCurveConstraintKind.Symmetric)
                continue;

            WeighAxis(request.Segments[constraint.Curve.Index]);
        }

        foreach (var relation in request.SegmentRelations)
            if (relation.Kind == SegmentRelationKind.Symmetric)
                WeighAxis(request.Segments[relation.Axis]);

        var weights = new double[columns.Count];
        for (var point = 0; point < perPoint.Length; point++)
        {
            AddWeight(x, point);
            AddWeight(y, point);
        }

        for (var column = 0; column < weights.Length; column++)
            if (weights[column] == 0)
                weights[column] = 1;

        return weights;

        void WeighAxis(SketchSegment2d axis)
        {
            perPoint[axis.Start] = 1e8;
            perPoint[axis.End] = 1e8;
        }

        void AddWeight(CoordinateGroups axis, int point)
        {
            var (root, _, members) = axis.GetCoordinate(point);
            if (members > 0 && columns.TryGetValue((axis, root), out var column))
                weights[column] += perPoint[point] / members;
        }
    }

    private static int PointCurveRowCount(PointCurveConstraintKind kind) =>
        kind is PointCurveConstraintKind.Midpoint or PointCurveConstraintKind.PointAlong or PointCurveConstraintKind.Symmetric
            ? 2 : 1;

    private enum PointCurveEquationKind
    {
        LineGap,
        LineDistance,
        LinearDiameter,
        RoundGap,
        CircleGap,
        CircleAlong,
        SegmentAlong,
        SegmentMidpoint,
        ArcAlong,
        MirrorMidpoint,
        MirrorDirection,
        Freeform,
    }

    private interface IFreeformPointEquation
    {
        double Evaluate(double[] values, ComponentJacobian? jacobian, int row, bool secondRow);
    }

    private readonly record struct PointCurveEquation(BoundPoint Point, BoundSegment Span, BoundPoint Center,
        BoundPoint OtherPoint, PointCurveEquationKind Kind, double Target = 0, bool SecondRow = false,
        SolveCoordinate Radius = default, bool Inside = false, IFreeformPointEquation? Freeform = null)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            if (Freeform is { } freeform)
                return freeform.Evaluate(values, jacobian, row, SecondRow);

            var point = Point.At(values);
            if (Kind is PointCurveEquationKind.CircleGap or PointCurveEquationKind.CircleAlong)
                return EvaluateCircle(point.OffsetFrom(Center.At(values)), values, jacobian, row);

            var start = Span.Start.At(values);
            var end = Span.End.At(values);
            switch (Kind)
            {
                case PointCurveEquationKind.SegmentAlong:
                case PointCurveEquationKind.SegmentMidpoint:
                    return EvaluateSegmentAlong(point, start, end, jacobian, row);
                case PointCurveEquationKind.ArcAlong:
                    return EvaluateArcAlong(point, start, end, Center.At(values), jacobian, row);
                case PointCurveEquationKind.RoundGap:
                    return EvaluateRoundGap(point, start, Center.At(values), jacobian, row);
                case PointCurveEquationKind.MirrorMidpoint:
                case PointCurveEquationKind.MirrorDirection:
                    return EvaluateSymmetry(point, OtherPoint.At(values), start, end, jacobian, row);
                default:
                    return EvaluateLineGap(point, start, end, jacobian, row);
            }
        }

        private double EvaluateSegmentAlong(Point2d point, Point2d start, Point2d end, ComponentJacobian? jacobian, int row)
        {
            var direction = end.OffsetFrom(start);
            var fraction = Kind == PointCurveEquationKind.SegmentMidpoint ||
                direction.Length > SketchCurveMeasurements2d.MinimumLength ? Target : 0;
            var gap = point.OffsetFrom(start) - direction * fraction;
            if (jacobian is not null)
            {
                var axis = Axis;
                Point.AddDerivative(jacobian, row, axis);
                Span.Start.AddDerivative(jacobian, row, axis * (fraction - 1));
                Span.End.AddDerivative(jacobian, row, axis * -fraction);
            }

            return gap[SecondRow ? 1 : 0];
        }

        private double EvaluateArcAlong(Point2d point, Point2d start, Point2d end, Point2d center, ComponentJacobian? jacobian, int row)
        {
            var radial = start.OffsetFrom(center);
            var endDirection = end.OffsetFrom(center);
            var phase = SketchCurveMeasurements2d.ArcFractionPhase(radial, endDirection, Target, out var phaseScale);
            var placed = radial.Rotate(phase);
            var axisIndex = SecondRow ? 1 : 0;
            if (jacobian is not null)
            {
                var axis = Axis;
                var angularWeight = SketchAngles2d.Perpendicular(placed)[axisIndex] * phaseScale;
                var startGradient = -axis.Rotate(-phase) + SketchAngles2d.Gradient(radial) * angularWeight;
                var endGradient = SketchAngles2d.Gradient(endDirection) * -angularWeight;
                Point.AddDerivative(jacobian, row, axis);
                Span.Start.AddDerivative(jacobian, row, startGradient);
                Span.End.AddDerivative(jacobian, row, endGradient);
                Center.AddDerivative(jacobian, row, -axis - startGradient - endGradient);
            }

            return (point.OffsetFrom(center) - placed)[axisIndex];
        }

        private double EvaluateCircle(Vector2d offset, double[] values, ComponentJacobian? jacobian, int row)
        {
            var radius = Radius.At(values);
            if (Kind == PointCurveEquationKind.CircleAlong)
            {
                var direction = SketchCurveMeasurements2d.CircleFractionDirection(radius, Target);
                if (jacobian is not null)
                {
                    Point.AddDerivative(jacobian, row, Axis);
                    Center.AddDerivative(jacobian, row, -Axis);
                    Radius.AddDerivative(jacobian, row, -direction.Dot(Axis));
                }

                return (offset - direction * radius)[SecondRow ? 1 : 0];
            }

            var length = offset.Length;
            var sign = Inside ? -1 : 1;
            if (jacobian is not null)
            {
                var gradient = UnitSlope(offset, length) * sign;
                Point.AddDerivative(jacobian, row, gradient);
                Center.AddDerivative(jacobian, row, -gradient);
                Radius.AddDerivative(jacobian, row, -sign);
            }

            return sign * (length - radius) - Target;
        }

        private double EvaluateRoundGap(Point2d point, Point2d start, Point2d center, ComponentJacobian? jacobian, int row)
        {
            var pointOffset = point.OffsetFrom(center);
            var radial = start.OffsetFrom(center);
            var length = pointOffset.Length;
            var radius = radial.Length;
            var sign = Inside ? -1 : 1;
            if (jacobian is not null)
            {
                var pointGradient = UnitSlope(pointOffset, length) * sign;
                var startGradient = UnitSlope(radial, radius) * -sign;
                Point.AddDerivative(jacobian, row, pointGradient);
                Span.Start.AddDerivative(jacobian, row, startGradient);
                Center.AddDerivative(jacobian, row, -pointGradient - startGradient);
            }

            return sign * (length - radius) - Target;
        }

        private double EvaluateLineGap(Point2d point, Point2d start, Point2d end, ComponentJacobian? jacobian, int row)
        {
            var projection = ProjectToLine(end.OffsetFrom(start), point.OffsetFrom(start), transverse: true);
            var value = projection.Value;
            var scale = 1d;
            if (Kind == PointCurveEquationKind.LinearDiameter)
                scale = value == 0 ? 0 : 2 * Math.Sign(value);
            else if (Kind == PointCurveEquationKind.LineDistance && Target > ResidualTolerance)
                scale = value < 0 ? -1 : 1;

            if (jacobian is not null)
            {
                Span.AddDerivative(jacobian, row, projection.DirectionGradient * scale);
                Span.Start.AddDerivative(jacobian, row, projection.OffsetGradient * -scale);
                Point.AddDerivative(jacobian, row, projection.OffsetGradient * scale);
            }

            return Kind switch
            {
                PointCurveEquationKind.LinearDiameter => 2 * Math.Abs(value) - Target,
                PointCurveEquationKind.LineDistance when Target > ResidualTolerance => Math.Abs(value) - Target,
                _ => value,
            };
        }

        private double EvaluateSymmetry(Point2d point, Point2d other, Point2d start, Point2d end,
            ComponentJacobian? jacobian, int row)
        {
            var midpointRow = Kind == PointCurveEquationKind.MirrorMidpoint;
            var offset = midpointRow
                ? (point.OffsetFrom(start) + other.OffsetFrom(start)) * 0.5
                : other.OffsetFrom(point);
            var projection = ProjectToLine(end.OffsetFrom(start), offset, midpointRow);
            if (jacobian is not null)
            {
                Span.AddDerivative(jacobian, row, projection.DirectionGradient);
                if (midpointRow)
                {
                    Span.Start.AddDerivative(jacobian, row, -projection.OffsetGradient);
                    Point.AddDerivative(jacobian, row, projection.OffsetGradient * 0.5);
                    OtherPoint.AddDerivative(jacobian, row, projection.OffsetGradient * 0.5);
                }
                else
                {
                    Point.AddDerivative(jacobian, row, -projection.OffsetGradient);
                    OtherPoint.AddDerivative(jacobian, row, projection.OffsetGradient);
                }
            }

            return projection.Value;
        }

        private Vector2d Axis => SecondRow ? new(0, 1) : new(1, 0);
    }

    private static (double Value, Vector2d DirectionGradient, Vector2d OffsetGradient) ProjectToLine(
        Vector2d direction, Vector2d offset, bool transverse)
    {
        var length = direction.Length;
        var scale = Math.Max(length, SketchCurveMeasurements2d.MinimumLength);
        var value = (transverse ? direction.Cross(offset) : direction.Dot(offset)) / scale;
        var directionGradient = transverse ? -SketchAngles2d.Perpendicular(offset) : offset;
        if (length > SketchCurveMeasurements2d.MinimumLength)
            directionGradient -= direction * (value / length);

        var offsetGradient = transverse ? SketchAngles2d.Perpendicular(direction) : direction;
        return (value, directionGradient * (1 / scale), offsetGradient * (1 / scale));
    }

    private static Vector2d UnitSlope(Vector2d vector, double length) =>
        length > 0 ? vector * (1 / length) : default;
}
