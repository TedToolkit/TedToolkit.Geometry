namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static CoordinateGroups PrepareEllipses(SketchSolveRequest2d request, CancellationToken cancellationToken,
        out bool[]? fixedPoints)
    {
        fixedPoints = null;
        var radii = new CoordinateGroups(request.Ellipses.Length);
        for (var index = 0; index < request.Ellipses.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ellipse = request.Ellipses[index];
            if ((uint)ellipse.Center >= (uint)request.Points.Length ||
                (uint)ellipse.MajorAxisEnd >= (uint)request.Points.Length || ellipse.Center == ellipse.MajorAxisEnd ||
                !(ellipse.MinorRadius >= ResidualTolerance && ellipse.MinorRadius <= MaximumCoordinate))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.Ellipses),
                    "An ellipse needs distinct point addresses and a positive perpendicular radius within the sketch range.");

            radii.Include(index, ellipse.MinorRadius, ellipse.IsFixed);
            if (ellipse.IsFixed)
            {
                fixedPoints ??= new bool[request.Points.Length];
                fixedPoints[ellipse.Center] = fixedPoints[ellipse.MajorAxisEnd] = true;
            }
        }

        foreach (var constraint in request.EllipseRadii)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)constraint.Ellipse >= (uint)request.Ellipses.Length ||
                !(constraint.Value >= ResidualTolerance && constraint.Value <= MaximumCoordinate))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.EllipseRadii),
                    "A radius dimension needs a known ellipse and a positive radius within the sketch range.");
        }

        return radii;
    }

    private readonly record struct BoundEllipse(BoundPoint Center, BoundPoint AxisEnd, SolveCoordinate MinorRadius)
    {
        public Vector2d Axis(double[] values) => AxisEnd.At(values).OffsetFrom(Center.At(values));
    }

    private enum EllipseEquationKind
    {
        MinorRadius,
        EqualMinor,
        EqualMajor,
    }

    private readonly record struct EllipseEquation(EllipseEquationKind Kind, SolveCoordinate FirstRadius,
        SolveCoordinate SecondRadius = default, double Target = 0, BoundEllipse First = default, BoundEllipse Second = default)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            if (Kind == EllipseEquationKind.EqualMajor)
            {
                var a = First.Axis(values);
                var b = Second.Axis(values);
                if (jacobian is not null)
                {
                    var da = UnitSlope(a, a.Length);
                    var db = UnitSlope(b, b.Length);
                    First.AxisEnd.AddDerivative(jacobian, row, da);
                    First.Center.AddDerivative(jacobian, row, -da);
                    Second.AxisEnd.AddDerivative(jacobian, row, -db);
                    Second.Center.AddDerivative(jacobian, row, db);
                }

                return a.Length - b.Length;
            }

            if (jacobian is not null)
                FirstRadius.AddDerivative(jacobian, row, 1);
            if (Kind == EllipseEquationKind.MinorRadius)
                return FirstRadius.At(values) - Target;

            if (jacobian is not null)
                SecondRadius.AddDerivative(jacobian, row, -1);
            return FirstRadius.At(values) - SecondRadius.At(values);
        }
    }

    private sealed record EllipsePointEquation(BoundPoint Point, BoundEllipse Ellipse, bool Along, double Fraction) :
        IFreeformPointEquation
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            var axis = Ellipse.Axis(values);
            var major = axis.Length;
            var minor = Ellipse.MinorRadius.At(values);
            var delta = Point.At(values).OffsetFrom(Ellipse.Center.At(values));
            if (!double.IsFinite(major) || !double.IsFinite(minor) || !double.IsFinite(delta.Length))
                return double.PositiveInfinity;

            if (major <= 1e-12 || minor <= 1e-12)
            {
                var gradient = Along ? secondRow ? new Vector2d(0, 1) : new Vector2d(1, 0) : UnitSlope(delta, delta.Length);
                if (jacobian is not null)
                {
                    Point.AddDerivative(jacobian, row, gradient);
                    Ellipse.Center.AddDerivative(jacobian, row, -gradient);
                }

                return Along ? delta.Dot(gradient) : delta.Length;
            }

            var direction = axis * (1 / major);
            var normal = SketchEllipseGeometry.Perpendicular(direction);
            return Along ? EvaluateAlong(major, minor, direction, normal, delta, jacobian, row, secondRow) :
                EvaluateIncidence(major, minor, direction, normal, delta, jacobian, row);
        }

        private double EvaluateIncidence(double major, double minor, Vector2d direction, Vector2d normal,
            Vector2d delta, ComponentJacobian? jacobian, int row)
        {
            var x = delta.Dot(direction) / major;
            var y = delta.Dot(normal) / minor;
            var radial = double.Hypot(x, y);
            var scale = Math.Min(major, minor);
            if (jacobian is not null)
            {
                // The ellipse residual in SolidCraft's sketch/solver.rs uses the local unit disk.
                var radialSlope = radial > 0 ? new Vector2d(x / radial, y / radial) : new Vector2d(1, 0);
                var gx = scale * radialSlope.X;
                var gy = scale * radialSlope.Y;
                var pointSlope = direction * (gx / major) + normal * (gy / minor);
                var turnSlope = gx * y * (minor / major) - gy * x * (major / minor);
                var majorSlope = -gx * x / major + (major <= minor ? radial - 1 : 0);
                var minorSlope = -gy * y / minor + (minor < major ? radial - 1 : 0);
                var endSlope = direction * majorSlope + normal * (turnSlope / major);
                Point.AddDerivative(jacobian, row, pointSlope);
                Ellipse.AxisEnd.AddDerivative(jacobian, row, endSlope);
                Ellipse.Center.AddDerivative(jacobian, row, -pointSlope - endSlope);
                Ellipse.MinorRadius.AddDerivative(jacobian, row, minorSlope);
            }

            return (radial - 1) * scale;
        }

        private double EvaluateAlong(double major, double minor, Vector2d direction, Vector2d normal,
            Vector2d delta, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            var (point, majorDerivative, minorDerivative) = SketchEllipseGeometry.Along(major, minor, Fraction,
                jacobian is not null);
            var axis = secondRow ? new Vector2d(0, 1) : new Vector2d(1, 0);
            var localAxis = new Vector2d(axis.Dot(direction), axis.Dot(normal));
            if (jacobian is not null)
            {
                var rotation = SketchEllipseGeometry.Perpendicular(point);
                var endSlope = direction * majorDerivative.Dot(localAxis) + normal * (rotation.Dot(localAxis) / major);
                Point.AddDerivative(jacobian, row, axis);
                Ellipse.AxisEnd.AddDerivative(jacobian, row, -endSlope);
                Ellipse.Center.AddDerivative(jacobian, row, endSlope - axis);
                Ellipse.MinorRadius.AddDerivative(jacobian, row, -minorDerivative.Dot(localAxis));
            }

            return delta.Dot(axis) - point.Dot(localAxis);
        }
    }
}
