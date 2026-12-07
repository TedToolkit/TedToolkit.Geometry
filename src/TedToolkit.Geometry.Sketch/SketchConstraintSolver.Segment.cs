namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private enum SegmentEquationKind
    {
        AxisAngle,
        IncludedAngle,
        Parallel,
        Perpendicular,
        EqualLength,
        CollinearStart,
        CollinearEnd,
        SymmetricStart,
        SymmetricEnd,
    }

    private readonly record struct BoundSegment(BoundPoint Start, BoundPoint End)
    {
        public double InitialLength => Start.Initial.DistanceTo(End.Initial);

        public Vector2d Direction(double[] values) => End.At(values).OffsetFrom(Start.At(values));

        public void AddDerivative(ComponentJacobian jacobian, int row, Vector2d directionGradient)
        {
            Start.AddDerivative(jacobian, row, -directionGradient);
            End.AddDerivative(jacobian, row, directionGradient);
        }
    }

    private readonly record struct SegmentEquation(BoundSegment First, BoundSegment Second,
        SegmentEquationKind Kind, double Target = 0, double AngleScale = 0, BoundSegment Axis = default,
        double OriginalFirstLength = 0, double OriginalSecondLength = 0)
    {
        public bool HasCollapsedAngleOperand(double[] values) => Kind switch
        {
            SegmentEquationKind.AxisAngle => First.Direction(values).Length < 1e-6 * OriginalFirstLength,
            SegmentEquationKind.IncludedAngle => First.Direction(values).Length < 1e-6 * OriginalFirstLength ||
                Second.Direction(values).Length < 1e-6 * OriginalSecondLength,
            _ => false,
        };

        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            var a = First.Direction(values);
            if (Kind is SegmentEquationKind.CollinearStart or SegmentEquationKind.CollinearEnd)
            {
                var point = Kind == SegmentEquationKind.CollinearStart ? Second.Start : Second.End;
                return EvaluateCollinearity(a, point, values, jacobian, row);
            }

            if (Kind is SegmentEquationKind.SymmetricStart or SegmentEquationKind.SymmetricEnd)
                return EvaluateSymmetry(a, Kind == SegmentEquationKind.SymmetricStart ? Second.Start : Second.End,
                    values, jacobian, row);

            if (Kind == SegmentEquationKind.AxisAngle)
            {
                if (jacobian is not null)
                    First.AddDerivative(jacobian, row, SketchAngles2d.Gradient(a) * AngleScale);

                return SketchAngles2d.Wrap(Math.Atan2(a.Y, a.X) - Target) * AngleScale;
            }

            var b = Second.Direction(values);
            var lengthA = a.Length;
            var lengthB = b.Length;
            var unitA = lengthA > 0 ? a * (1 / lengthA) : default;
            var unitB = lengthB > 0 ? b * (1 / lengthB) : default;
            double residual;
            Vector2d gradientA;
            Vector2d gradientB;
            switch (Kind)
            {
                case SegmentEquationKind.EqualLength:
                    residual = lengthA - lengthB;
                    gradientA = unitA;
                    gradientB = -unitB;
                    break;
                case SegmentEquationKind.IncludedAngle:
                    var difference = SketchAngles2d.Wrap(SketchAngles2d.Between(a, b) - Target);
                    // Use a fixed scale so an angular error cannot shorten a free reference span.
                    residual = difference * AngleScale;
                    var angleScale = lengthA > 0 && lengthB > 0 ? AngleScale : 0;
                    gradientA = -SketchAngles2d.Gradient(a) * angleScale;
                    gradientB = SketchAngles2d.Gradient(b) * angleScale;
                    break;
                default:
                    var parallel = Kind == SegmentEquationKind.Parallel;
                    var lengthProduct = lengthA * lengthB;
                    var scale = Math.Max(lengthProduct, 1e-12);
                    residual = (parallel ? a.Cross(b) : a.Dot(b)) / scale;
                    gradientA = parallel ? -SketchAngles2d.Perpendicular(b) : b;
                    gradientB = parallel ? SketchAngles2d.Perpendicular(a) : a;
                    if (lengthProduct > 1e-12)
                    {
                        gradientA -= unitA * (residual * lengthB);
                        gradientB -= unitB * (residual * lengthA);
                    }

                    gradientA *= 1 / scale;
                    gradientB *= 1 / scale;
                    break;
            }

            if (jacobian is not null)
            {
                First.AddDerivative(jacobian, row, gradientA);
                Second.AddDerivative(jacobian, row, gradientB);
            }

            return residual;
        }

        private double EvaluateCollinearity(Vector2d direction, BoundPoint point, double[] values, ComponentJacobian? jacobian, int row)
        {
            var offset = point.At(values).OffsetFrom(First.Start.At(values));
            var projection = ProjectToLine(direction, offset, transverse: true);
            if (jacobian is not null)
            {
                First.AddDerivative(jacobian, row, projection.DirectionGradient);
                First.Start.AddDerivative(jacobian, row, -projection.OffsetGradient);
                point.AddDerivative(jacobian, row, projection.OffsetGradient);
            }

            return projection.Value;
        }

        private double EvaluateSymmetry(Vector2d direction, BoundPoint point, double[] values, ComponentJacobian? jacobian, int row)
        {
            var axisVector = Axis.Direction(values);
            var axisLength = axisVector.Length;
            var length = direction.Length;
            const double Minimum = SketchCurveMeasurements2d.MinimumLength;
            if (axisLength <= Minimum || length <= Minimum || Second.Direction(values).Length <= Minimum)
                return 1;

            var axis = axisVector * (1 / axisLength);
            var unitDirection = direction * (1 / length);
            var origin = Axis.Start.At(values);
            var anchor = First.Start.At(values).OffsetFrom(origin);
            var mirroredDirection = Reflect(axis, unitDirection);
            var offset = point.At(values).OffsetFrom(origin) - Reflect(axis, anchor);
            if (jacobian is not null)
            {
                var directionGradient = -SketchAngles2d.Perpendicular(offset);
                var offsetGradient = SketchAngles2d.Perpendicular(mirroredDirection);
                var anchorGradient = -Reflect(axis, offsetGradient);
                var reflectedGradient = Reflect(axis, directionGradient);
                var axisGradient = ReflectionAxisGradient(axis, unitDirection, directionGradient) -
                    ReflectionAxisGradient(axis, anchor, offsetGradient);

                First.AddDerivative(jacobian, row, NormalizeGradient(unitDirection, length, reflectedGradient));
                First.Start.AddDerivative(jacobian, row, anchorGradient);
                Axis.AddDerivative(jacobian, row, NormalizeGradient(axis, axisLength, axisGradient));
                Axis.Start.AddDerivative(jacobian, row, -offsetGradient - anchorGradient);
                point.AddDerivative(jacobian, row, offsetGradient);
            }

            return mirroredDirection.Cross(offset);
        }

        private static Vector2d Reflect(Vector2d axis, Vector2d vector) => axis * (2 * axis.Dot(vector)) - vector;

        private static Vector2d ReflectionAxisGradient(Vector2d axis, Vector2d vector, Vector2d gradient) =>
            (gradient * axis.Dot(vector) + vector * axis.Dot(gradient)) * 2;

        private static Vector2d NormalizeGradient(Vector2d unit, double length, Vector2d gradient) =>
            (gradient - unit * unit.Dot(gradient)) * (1 / length);
    }

    private static double SegmentLength(SketchSegment2d segment, ReadOnlySpan<SketchPoint2d> points) =>
        points[segment.Start].Position.DistanceTo(points[segment.End].Position);

    private readonly record struct PreferredSegmentLength(BoundSegment Segment, double Length)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            var direction = Segment.Direction(values);
            var length = direction.Length;
            if (jacobian is not null)
                Segment.AddDerivative(jacobian, row, UnitSlope(direction, length));

            return length - Length;
        }
    }

    private static List<PreferredSegmentLength> SeedSymmetryLengths(IEnumerable<SegmentEquation> equations, double[] solved, double[] candidate)
    {
        var seen = new HashSet<BoundSegment>();
        var preferences = new List<PreferredSegmentLength>();
        foreach (var equation in equations)
        {
            if (equation.Kind != SegmentEquationKind.SymmetricStart)
                continue;

            TrySeed(equation.First);
            TrySeed(equation.Second);
        }

        return preferences;

        void TrySeed(BoundSegment segment)
        {
            if (!seen.Add(segment) || (!segment.Start.CanMove && !segment.End.CanMove))
                return;

            var oldStart = segment.Start.Initial;
            var oldEnd = segment.End.Initial;
            var oldDirection = oldEnd.OffsetFrom(oldStart);
            var oldLength = oldDirection.Length;
            var start = segment.Start.At(solved);
            var end = segment.End.At(solved);
            var direction = end.OffsetFrom(start);
            var length = direction.Length;
            if (oldLength <= SketchCurveMeasurements2d.MinimumLength ||
                Math.Abs(length - oldLength) <= 1e-12 * oldLength || !direction.TryUnitize(out var unit) ||
                Math.Abs(unit.Cross(oldDirection)) <= 1e-12 * oldLength)
                return;

            if (oldDirection.Dot(unit) < 0)
                unit = -unit;

            if (segment.Start.CanMove && segment.End.CanMove)
            {
                var middle = oldStart.OffsetFrom(start) + oldDirection * 0.5;
                var place = start.OffsetFrom(end);
                var half = unit * (oldLength * 0.5);
                var projected = unit * middle.Dot(unit);
                segment.Start.Offset(candidate, projected - half);
                segment.End.Offset(candidate, projected + half + place);
            }
            else if (segment.Start.CanMove)
                segment.Start.Offset(candidate, direction - unit * oldLength);
            else
                segment.End.Offset(candidate, unit * oldLength - direction);

            preferences.Add(new(segment, oldLength));
        }
    }

    private static void NudgeSegmentAngles(SegmentEquation[] equations, double[] values)
    {
        foreach (var equation in equations)
        {
            if (equation.Kind != SegmentEquationKind.AxisAngle)
                continue;

            var direction = equation.First.Direction(values);
            var delta = SketchAngles2d.Wrap(Math.Atan2(direction.Y, direction.X) - equation.Target);
            if (Math.Abs(delta) < Math.PI - 1e-5)
                continue;

            // Leave the discontinuity of the wrapped angle before forming its first Jacobian.
            var shift = direction.Rotate(-Math.Sign(delta) * 0.01) - direction;
            if (equation.First.End.CanMove)
                equation.First.End.Offset(values, shift);
            else
                equation.First.Start.Offset(values, -shift);
        }
    }
}
