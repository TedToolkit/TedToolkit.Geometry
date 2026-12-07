namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static void ValidateCurvePairConstraints(SketchSolveRequest2d request, CoordinateGroups x,
        CoordinateGroups y, List<ExactRelation> exactRelations, CancellationToken cancellationToken)
    {
        const string Parameter = nameof(SketchSolveRequest2d.CurvePairConstraints);
        for (var index = 0; index < request.CurvePairConstraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = request.CurvePairConstraints[index];
            var first = constraint.First;
            var second = constraint.Second;
            if (!ContainsCurve(request, first) || !ContainsCurve(request, second) || first == second)
                throw new ArgumentOutOfRangeException(Parameter, "A curve pair needs two distinct, known curve addresses.");

            var firstLine = first.Kind == SketchCurveKind2d.Segment;
            var secondLine = second.Kind == SketchCurveKind2d.Segment;
            var firstRound = first.Kind is SketchCurveKind2d.Circle or SketchCurveKind2d.Arc;
            var secondRound = second.Kind is SketchCurveKind2d.Circle or SketchCurveKind2d.Arc;
            var compatible = constraint.Kind switch
            {
                CurvePairConstraintKind.LineRoundDistance => (firstLine && secondRound) || (secondLine && firstRound),
                CurvePairConstraintKind.RoundDistance or CurvePairConstraintKind.EqualRadius or
                    CurvePairConstraintKind.Concentric => firstRound && secondRound,
                CurvePairConstraintKind.SlotOverallLength =>
                    first.Kind == SketchCurveKind2d.Arc && second.Kind == SketchCurveKind2d.Arc,
                CurvePairConstraintKind.Tangent => (firstLine || firstRound) && (secondLine || secondRound) &&
                    (!firstLine || !secondLine) || IsFreeform(first) || IsFreeform(second),
                CurvePairConstraintKind.EqualEllipseAxes or CurvePairConstraintKind.EqualEllipseMinorRadius =>
                    first.Kind == SketchCurveKind2d.Ellipse && second.Kind == SketchCurveKind2d.Ellipse,
                CurvePairConstraintKind.Smooth => SharedEnd(request, request.Arcs, first, second).HasValue,
                _ => false,
            };
            if (!compatible)
                throw new ArgumentOutOfRangeException(Parameter, "The curve types do not support this relation.");
            if ((constraint.Kind is CurvePairConstraintKind.LineRoundDistance or CurvePairConstraintKind.RoundDistance
                or CurvePairConstraintKind.SlotOverallLength) && !(constraint.Value >= 0 && constraint.Value <= MaximumCoordinate))
                throw new ArgumentOutOfRangeException(Parameter, "A driving dimension is outside the supported range.");

            if (constraint.Kind == CurvePairConstraintKind.RoundDistance && !Enum.IsDefined(constraint.GapKind))
                throw new ArgumentOutOfRangeException(Parameter, "The round gap kind is unsupported.");

            if (constraint.Kind == CurvePairConstraintKind.SlotOverallLength)
            {
                var width = SlotCapRadius(request, first, second) + SlotCapRadius(request, second, first);
                if (constraint.Value <= width + ResidualTolerance)
                    throw new ArgumentOutOfRangeException(Parameter, "Overall slot length must exceed the cap width.");
            }
            else if (constraint.Kind == CurvePairConstraintKind.Concentric)
            {
                var firstCenter = RoundCenter(request, first);
                var secondCenter = RoundCenter(request, second);
                var owner = new SketchConstraintRef2d(SketchConstraintFamily2d.CurvePair, index);
                exactRelations.Add(new(ExactAxis.Position, firstCenter, secondCenter, owner));
                x.Join(firstCenter, secondCenter, owner);
                y.Join(firstCenter, secondCenter, owner);
            }
        }
    }

    private static bool ContainsCurve(SketchSolveRequest2d request, SketchCurveRef2d curve) => curve.Kind switch
    {
        SketchCurveKind2d.Segment => (uint)curve.Index < (uint)request.Segments.Length,
        SketchCurveKind2d.Circle => (uint)curve.Index < (uint)request.Circles.Length,
        SketchCurveKind2d.Arc => (uint)curve.Index < (uint)request.Arcs.Length,
        SketchCurveKind2d.Ellipse => (uint)curve.Index < (uint)request.Ellipses.Length,
        SketchCurveKind2d.Conic => (uint)curve.Index < (uint)request.Conics.Length,
        SketchCurveKind2d.ControlSpline => (uint)curve.Index < (uint)request.ControlSplines.Length,
        SketchCurveKind2d.FitSpline => (uint)curve.Index < (uint)request.FitSplines.Length,
        _ => false,
    };

    private static bool IsFreeform(SketchCurveRef2d curve) => curve.Kind is SketchCurveKind2d.Ellipse or
        SketchCurveKind2d.Conic or SketchCurveKind2d.ControlSpline or SketchCurveKind2d.FitSpline;

    private static bool UsesContactEquation(CurvePairConstraint2d pair) => pair.Kind == CurvePairConstraintKind.Smooth ||
        (pair.Kind == CurvePairConstraintKind.Tangent && (IsFreeform(pair.First) || IsFreeform(pair.Second)));

    private static int RoundCenter(SketchSolveRequest2d request, SketchCurveRef2d curve) =>
        curve.Kind == SketchCurveKind2d.Circle ? request.Circles[curve.Index].Center : request.Arcs[curve.Index].Center;

    private static double SlotCapRadius(SketchSolveRequest2d request, SketchCurveRef2d cap, SketchCurveRef2d other)
    {
        var equal = false;
        foreach (var relation in request.CurvePairConstraints)
        {
            if (relation.Kind == CurvePairConstraintKind.EqualRadius &&
                ((relation.First == cap && relation.Second == other) || (relation.Second == cap && relation.First == other)))
            {
                equal = true;
                break;
            }
        }

        foreach (var dimension in request.ArcConstraints)
        {
            if (dimension.Arc != cap.Index && !(equal && dimension.Arc == other.Index))
                continue;

            if (dimension.Kind == ArcConstraintKind.Radius)
                return dimension.Value;
            if (dimension.Kind == ArcConstraintKind.Diameter)
                return dimension.Value * 0.5;
        }

        var arc = request.Arcs[cap.Index];
        return request.Points[arc.Center].Position.DistanceTo(request.Points[arc.Start].Position);
    }

    private static CoordinateGroups CoincidentPoints(SketchSolveRequest2d request)
    {
        var groups = new CoordinateGroups(request.Points.Length);
        foreach (var constraint in request.PointConstraints)
            if (constraint.Kind == PointConstraintKind.Coincident)
                groups.Join(constraint.First, constraint.Second);

        return groups;
    }

    private static int? FindTangentContact(SketchSolveRequest2d request, ReadOnlySpan<SketchArc2d> arcs,
        SketchCurveRef2d first, SketchCurveRef2d second, CoordinateGroups coincidence)
    {
        var firstEnds = CurveEnds(request, arcs, first);
        var secondEnds = CurveEnds(request, arcs, second);
        foreach (var point in firstEnds)
            if (secondEnds.Contains(point))
                return point;

        var firstAttached = new List<int>();
        var secondAttached = new List<int>();
        foreach (var constraint in request.PointCurveConstraints)
        {
            if (constraint.Kind != PointCurveConstraintKind.OnCurve)
                continue;

            if (constraint.Curve == first)
                firstAttached.Add(constraint.Point);
            if (constraint.Curve == second)
                secondAttached.Add(constraint.Point);
        }

        foreach (var point in firstEnds)
            if (secondAttached.Contains(point))
                return point;
        foreach (var point in secondEnds)
            if (firstAttached.Contains(point))
                return point;

        if (IsFreeform(first))
            firstAttached.Clear();
        if (IsFreeform(second))
            secondAttached.Clear();
        firstAttached.Sort();
        secondAttached.Sort();
        firstAttached.InsertRange(0, firstEnds);
        secondAttached.InsertRange(0, secondEnds);
        foreach (var constraint in request.PointCurveConstraints)
        {
            if (constraint.Kind != PointCurveConstraintKind.Midpoint)
                continue;

            if (constraint.Curve == first)
                firstAttached.Add(constraint.Point);
            if (constraint.Curve == second)
                secondAttached.Add(constraint.Point);
        }

        var secondByRoot = new Dictionary<int, int>();
        foreach (var point in secondAttached)
            secondByRoot.TryAdd(coincidence.GetCoordinate(point).Root, point);

        foreach (var point in firstAttached)
            if (secondByRoot.TryGetValue(coincidence.GetCoordinate(point).Root, out var match))
                return IsFreeform(first) ? point : IsFreeform(second) || first.Kind == SketchCurveKind2d.Segment ? match : point;

        return null;
    }

    private static int[] CurveEnds(SketchSolveRequest2d request, ReadOnlySpan<SketchArc2d> arcs,
        SketchCurveRef2d curve) => curve.Kind switch
    {
        SketchCurveKind2d.Segment => [request.Segments[curve.Index].Start, request.Segments[curve.Index].End],
        SketchCurveKind2d.Arc => [arcs[curve.Index].Start, arcs[curve.Index].End],
        SketchCurveKind2d.Conic => [request.Conics[curve.Index].Start, request.Conics[curve.Index].End],
        SketchCurveKind2d.ControlSpline when !request.ControlSplines[curve.Index].IsPeriodic =>
            [request.ControlSplines[curve.Index].Points[0], request.ControlSplines[curve.Index].Points[^1]],
        SketchCurveKind2d.FitSpline when !request.FitSplines[curve.Index].IsPeriodic =>
            [request.FitSplines[curve.Index].Points[0], request.FitSplines[curve.Index].Points[^1]],
        _ => [],
    };

    private static int? SharedEnd(SketchSolveRequest2d request, ReadOnlySpan<SketchArc2d> arcs, SketchCurveRef2d first,
        SketchCurveRef2d second)
    {
        var secondEnds = CurveEnds(request, arcs, second);
        foreach (var point in CurveEnds(request, arcs, first))
            if (secondEnds.Contains(point))
                return point;
        return null;
    }

    private readonly record struct BoundRound(BoundPoint Center, BoundPoint Start, SolveCoordinate Radius, bool IsCircle,
        double? DrivenArcRadius = null)
    {
        public double GetRadius(double[] values) => IsCircle
            ? Radius.At(values)
            : Start.At(values).DistanceTo(Center.At(values));

        public double? KnownRadius(double[] values) => IsCircle
            ? Radius.Column < 0 ? Radius.At(values) : null
            : DrivenArcRadius ?? (!Center.CanMove && !Start.CanMove ? GetRadius(values) : null);

        public void AddRadiusDerivative(double[] values, ComponentJacobian jacobian, int row, double weight)
        {
            if (IsCircle)
            {
                Radius.AddDerivative(jacobian, row, weight);
                return;
            }

            var radial = Start.At(values).OffsetFrom(Center.At(values));
            var gradient = UnitSlope(radial, radial.Length) * weight;
            Start.AddDerivative(jacobian, row, gradient);
            Center.AddDerivative(jacobian, row, -gradient);
        }
    }

    private readonly record struct CurvePairEquation(CurvePairConstraint2d Constraint, BoundRound First, BoundRound Second,
        BoundSegment Line, BoundPoint? Contact, bool HasLine)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            if (HasLine)
                return Contact is { } touch ? EvaluateLineContact(values, jacobian, row, touch) :
                    EvaluateLineGap(values, jacobian, row);

            return Contact is { } point ? EvaluateRoundContact(values, jacobian, row, point) :
                EvaluateRoundGap(values, jacobian, row);
        }

        public bool HasInvalidTangency(double[] values)
        {
            const double TangencyTolerance = 1e-6;
            if (Constraint.Kind != CurvePairConstraintKind.Tangent)
                return false;

            // Check the supporting geometry as well as the contact row before publishing the pose.
            return First.GetRadius(values) < TangencyTolerance ||
                (!HasLine && Second.GetRadius(values) < TangencyTolerance) ||
                Math.Abs(GetSupportingTangencyResidual(values)) >= TangencyTolerance;
        }

        public double GetSupportingTangencyResidual(double[] values)
        {
            if (Constraint.Kind != CurvePairConstraintKind.Tangent)
                return 0;

            return HasLine ? EvaluateLineGap(values, null, 0) : EvaluateRoundGap(values, null, 0);
        }

        // These round constraints read as a center-distance locus in SolidCraft's sketch/loci.rs.
        // When the centers coincide and only one coordinate can separate them, the locus offers
        // two positions. The other driving rows can distinguish the candidates.
        public bool TryGetCoincidentCenterSeparations(double[] values, out Vector2d positive, out Vector2d negative)
        {
            positive = negative = default;
            if (!First.IsCircle || !Second.IsCircle || !TryGetCoincidentCenterDistance(values, out var distance))
                return false;

            var separateX = First.Center.X.Column != Second.Center.X.Column;
            var separateY = First.Center.Y.Column != Second.Center.Y.Column;
            if (separateX == separateY)
                return false;

            var offset = Second.Center.At(values).OffsetFrom(First.Center.At(values));
            var axis = separateX ? new Vector2d(1, 0) : new Vector2d(0, 1);
            var along = offset.Dot(axis);
            var across = Math.Abs(offset.Cross(axis));
            if (distance <= Math.Max(across, ResidualTolerance))
                return false;

            var separation = Math.Sqrt((distance - across) * (distance + across));
            positive = axis * (separation - along);
            negative = axis * (-separation - along);
            return true;
        }

        public bool TryGetCoincidentCenterDistance(double[] values, out double distance)
        {
            if (GetCenterDistance(values) is { } separation && separation > ResidualTolerance &&
                First.Center.At(values).DistanceTo(Second.Center.At(values)) <= ResidualTolerance)
            {
                distance = separation;
                return true;
            }

            distance = 0;
            return false;
        }

        public double? GetCenterDistance(double[] values)
        {
            if (HasLine || Contact.HasValue ||
                Constraint.Kind is not (CurvePairConstraintKind.RoundDistance or CurvePairConstraintKind.Tangent or
                    CurvePairConstraintKind.SlotOverallLength) ||
                First.KnownRadius(values) is not { } a || Second.KnownRadius(values) is not { } b)
                return null;

            return Constraint.Kind switch
            {
                CurvePairConstraintKind.RoundDistance when Constraint.GapKind == RoundGapKind.Apart => a + b + Constraint.Value,
                CurvePairConstraintKind.RoundDistance when Constraint.GapKind == RoundGapKind.Crossing => a + b - Constraint.Value,
                CurvePairConstraintKind.RoundDistance => Math.Abs(a - b) - Constraint.Value,
                CurvePairConstraintKind.Tangent => IsExternalTangency() ? a + b : Math.Abs(a - b),
                _ => Constraint.Value - a - b,
            };
        }

        public double? GetLineOffset(double[] values)
        {
            if (!HasLine || Contact.HasValue || First.KnownRadius(values) is not { } radius)
                return null;

            return Constraint.Kind == CurvePairConstraintKind.Tangent ? radius :
                radius + (Constraint.Inside ? -Constraint.Value : Constraint.Value);
        }

        private bool IsExternalTangency()
        {
            var a = First.IsCircle ? First.Radius.Initial : First.Center.Initial.DistanceTo(First.Start.Initial);
            var b = Second.IsCircle ? Second.Radius.Initial : Second.Center.Initial.DistanceTo(Second.Start.Initial);
            var distance = First.Center.Initial.DistanceTo(Second.Center.Initial);
            return Math.Abs(distance - (a + b)) <= Math.Abs(distance - Math.Abs(a - b));
        }

        public void ShiftCenters(double[] values, Vector2d delta)
        {
            Shift(First.Center.X, Second.Center.X, delta.X);
            Shift(First.Center.Y, Second.Center.Y, delta.Y);

            void Shift(SolveCoordinate first, SolveCoordinate second, double change)
            {
                if (first.Column >= 0 && second.Column >= 0)
                {
                    // Each coordinate step has unit squared motion for its whole equality group.
                    var firstWeight = first.Scale * first.Scale;
                    var secondWeight = second.Scale * second.Scale;
                    var total = firstWeight + secondWeight;
                    first.Offset(values, -change * firstWeight / total);
                    second.Offset(values, change * secondWeight / total);
                }
                else
                {
                    first.Offset(values, -change);
                    second.Offset(values, change);
                }
            }
        }

        private double EvaluateLineGap(double[] values, ComponentJacobian? jacobian, int row)
        {
            var direction = Line.Direction(values);
            var offset = First.Center.At(values).OffsetFrom(Line.Start.At(values));
            var projection = ProjectToLine(direction, offset, transverse: true);
            var hasDimension = Constraint.Kind == CurvePairConstraintKind.LineRoundDistance;
            var sign = hasDimension && Constraint.Inside ? -1 : 1;
            if (jacobian is not null)
            {
                var scale = sign * Math.Sign(projection.Value);
                var gradient = projection.OffsetGradient * scale;
                Line.AddDerivative(jacobian, row, projection.DirectionGradient * scale);
                Line.Start.AddDerivative(jacobian, row, -gradient);
                First.Center.AddDerivative(jacobian, row, gradient);
                First.AddRadiusDerivative(values, jacobian, row, -sign);
            }

            return sign * (Math.Abs(projection.Value) - First.GetRadius(values)) - (hasDimension ? Constraint.Value : 0);
        }

        private double EvaluateLineContact(double[] values, ComponentJacobian? jacobian, int row, BoundPoint point)
        {
            var direction = Line.Direction(values);
            var offset = point.At(values).OffsetFrom(First.Center.At(values));
            var projection = ProjectToLine(direction, offset, transverse: false);
            if (jacobian is not null)
            {
                Line.AddDerivative(jacobian, row, projection.DirectionGradient);
                point.AddDerivative(jacobian, row, projection.OffsetGradient);
                First.Center.AddDerivative(jacobian, row, -projection.OffsetGradient);
            }

            return projection.Value;
        }

        private double EvaluateRoundGap(double[] values, ComponentJacobian? jacobian, int row)
        {
            var firstRadius = First.GetRadius(values);
            var secondRadius = Second.GetRadius(values);
            if (Constraint.Kind == CurvePairConstraintKind.EqualRadius)
            {
                if (jacobian is not null)
                {
                    First.AddRadiusDerivative(values, jacobian, row, 1);
                    Second.AddRadiusDerivative(values, jacobian, row, -1);
                }

                return firstRadius - secondRadius;
            }

            var offset = Second.Center.At(values).OffsetFrom(First.Center.At(values));
            var distance = offset.Length;
            var radiusOrder = Math.Sign(firstRadius - secondRadius);
            var outside = SketchCurveMeasurements2d.RoundGap(distance, firstRadius, secondRadius, RoundGapKind.Apart);
            var nested = SketchCurveMeasurements2d.RoundGap(distance, firstRadius, secondRadius, RoundGapKind.Nested);
            var (residual, centerWeight, firstWeight, secondWeight) = Constraint.Kind switch
            {
                CurvePairConstraintKind.SlotOverallLength => (distance + firstRadius + secondRadius - Constraint.Value, 1, 1, 1),
                CurvePairConstraintKind.RoundDistance when Constraint.GapKind == RoundGapKind.Crossing =>
                    (SketchCurveMeasurements2d.RoundGap(distance, firstRadius, secondRadius, RoundGapKind.Crossing) -
                        Constraint.Value, -1, 1, 1),
                CurvePairConstraintKind.RoundDistance when Constraint.GapKind == RoundGapKind.Nested =>
                    (nested - Constraint.Value, -1, radiusOrder, -radiusOrder),
                CurvePairConstraintKind.RoundDistance => (outside - Constraint.Value, 1, -1, -1),
                CurvePairConstraintKind.Tangent when Math.Abs(nested) < Math.Abs(outside) =>
                    (-nested, 1, -radiusOrder, radiusOrder),
                _ => (outside, 1, -1, -1),
            };

            if (jacobian is not null)
            {
                var gradient = UnitSlope(offset, distance) * centerWeight;
                First.Center.AddDerivative(jacobian, row, -gradient);
                Second.Center.AddDerivative(jacobian, row, gradient);
                First.AddRadiusDerivative(values, jacobian, row, firstWeight);
                Second.AddRadiusDerivative(values, jacobian, row, secondWeight);
            }

            return residual;
        }

        private double EvaluateRoundContact(double[] values, ComponentJacobian? jacobian, int row, BoundPoint point)
        {
            var contact = point.At(values);
            var first = contact.OffsetFrom(First.Center.At(values));
            var second = contact.OffsetFrom(Second.Center.At(values));
            var lengthA = first.Length;
            var lengthB = second.Length;
            var scale = Math.Max(lengthA + lengthB, SketchCurveMeasurements2d.MinimumLength);
            var residual = first.Cross(second) / scale;
            if (jacobian is not null)
            {
                var gradientA = -SketchAngles2d.Perpendicular(second);
                var gradientB = SketchAngles2d.Perpendicular(first);
                if (lengthA + lengthB > SketchCurveMeasurements2d.MinimumLength)
                {
                    gradientA -= UnitSlope(first, lengthA) * residual;
                    gradientB -= UnitSlope(second, lengthB) * residual;
                }

                gradientA *= 1 / scale;
                gradientB *= 1 / scale;
                First.Center.AddDerivative(jacobian, row, -gradientA);
                Second.Center.AddDerivative(jacobian, row, -gradientB);
                point.AddDerivative(jacobian, row, gradientA + gradientB);
            }

            return residual;
        }
    }
}
