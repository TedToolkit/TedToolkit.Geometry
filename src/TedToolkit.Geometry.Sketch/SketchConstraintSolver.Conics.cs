namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static void ValidateConics(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        foreach (var conic in request.Conics)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)conic.Start >= (uint)request.Points.Length || (uint)conic.Apex >= (uint)request.Points.Length ||
                (uint)conic.End >= (uint)request.Points.Length || !(conic.Rho > 1e-6 && conic.Rho < 1 - 1e-6))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.Conics),
                    "A conic needs three known control points and a shape strictly between 1e-6 and 1 - 1e-6.");
        }
    }

    private readonly record struct BoundConic(BoundPoint Start, BoundPoint Apex, BoundPoint End, double Weight);

    private sealed record ConicPointEquation(BoundPoint Point, BoundConic Conic, bool Along, double Fraction) :
        IFreeformPointEquation
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            var start = Conic.Start.At(values);
            var apex = Conic.Apex.At(values).OffsetFrom(start);
            var end = Conic.End.At(values).OffsetFrom(start);
            var point = Point.At(values).OffsetFrom(start);
            if (!IsFinite(apex) || !IsFinite(end) || !IsFinite(point))
                return double.PositiveInfinity;

            var curve = SketchConicGeometry.Create(apex, end, Conic.Weight);
            return Along ? EvaluateAlong(curve, point, jacobian, row, secondRow) : EvaluateIncidence(curve, point, jacobian, row);

            static bool IsFinite(Vector2d offset) => double.IsFinite(offset.X) && double.IsFinite(offset.Y);
        }

        private double EvaluateIncidence(BSplineCurve curve, Vector2d point, ComponentJacobian? jacobian, int row)
        {
            try
            {
                if (!TryMeasureSplineGap(curve, point, out var gap, out var parameter, out _, out var gradient))
                    return gap;

                if (jacobian is not null)
                {
                    var weight = SketchConicGeometry.Basis(parameter, Conic.Weight);
                    Point.AddDerivative(jacobian, row, gradient);
                    Conic.Start.AddDerivative(jacobian, row, gradient * -weight.X);
                    Conic.Apex.AddDerivative(jacobian, row, gradient * -weight.Y);
                    Conic.End.AddDerivative(jacobian, row, gradient * -weight.Z);
                }

                return gap;
            }
            catch (ArithmeticException)
            {
                return double.PositiveInfinity;
            }
        }

        private double EvaluateAlong(BSplineCurve curve, Vector2d point, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            Span<Vector2d> parameterGradients = jacobian is null ? [] : stackalloc Vector2d[3];
            var parameter = SketchConicGeometry.AlongParameter(curve, Conic.Weight, Fraction, parameterGradients);
            var (at, tangent) = curve.EvaluateWithDerivative(parameter);
            var axis = secondRow ? new Vector2d(0, 1) : new Vector2d(1, 0);
            if (jacobian is not null)
            {
                var speed = secondRow ? tangent.Y : tangent.X;
                var weight = SketchConicGeometry.Basis(parameter, Conic.Weight);
                Point.AddDerivative(jacobian, row, axis);
                Conic.Start.AddDerivative(jacobian, row, axis * -weight.X - parameterGradients[0] * speed);
                Conic.Apex.AddDerivative(jacobian, row, axis * -weight.Y - parameterGradients[1] * speed);
                Conic.End.AddDerivative(jacobian, row, axis * -weight.Z - parameterGradients[2] * speed);
            }

            return secondRow ? point.Y - at.Y : point.X - at.X;
        }
    }
}
