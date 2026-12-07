namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const int MaximumControlPoints = 500;

    private static bool[]? ValidateControlSplines(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        bool[]? fixedPoints = null;
        Span<Point3d> template = request.ControlSplines.IsEmpty ? [] : stackalloc Point3d[MaximumControlPoints];
        template.Clear();
        foreach (var spline in request.ControlSplines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (spline.Points.IsDefaultOrEmpty || spline.Points.Length is < 2 or > MaximumControlPoints ||
                spline.Degree is < 1 or > SketchControlSplineGeometry.MaximumDegree ||
                (spline.IsPeriodic && (spline.Degree < 3 || spline.Degree >= spline.Points.Length || !spline.Knots.IsDefaultOrEmpty)) ||
                (!spline.Weights.IsDefaultOrEmpty && spline.Knots.IsDefaultOrEmpty))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ControlSplines),
                    "A control spline needs a supported polygon and degree. Only open splines can carry authored knots and weights.");

            foreach (var index in spline.Points)
            {
                if ((uint)index >= (uint)request.Points.Length)
                    throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ControlSplines),
                        "A spline refers to an unknown control point.");
                if (spline.IsFixed)
                    (fixedPoints ??= new bool[request.Points.Length])[index] = true;
            }

            try
            {
                var curve = SketchControlSplineGeometry.Build(spline, template[..spline.Points.Length]);
                if (!double.IsFinite(curve.DomainEnd - curve.DomainStart))
                    throw new ArgumentException("The active knot interval must have a finite length.");
            }
            catch (ArgumentException reason)
            {
                throw new ArgumentException("The control spline's knot vector or weights are invalid.",
                    nameof(SketchSolveRequest2d.ControlSplines), reason);
            }
        }

        return fixedPoints;
    }

    private static bool TryMeasureSplineGap(BSplineCurve curve, Vector2d point, out double gap, out double parameter,
        out SplineKnotSide side, out Vector2d gradient)
    {
        gap = double.PositiveInfinity;
        parameter = default;
        side = default;
        gradient = default;
        if (curve.DropPoint(new(point.X, point.Y, 0)).Solution is not { } foot)
            return false;

        parameter = foot.Parameters.Min;
        side = foot.Side;
        var offset = point - new Vector2d(foot.Point.X, foot.Point.Y);
        var tangent = curve.EvaluateWithDerivative(parameter, side).Derivative;
        var length = offset.Length;
        var sign = tangent.X * offset.Y - tangent.Y * offset.X < 0 ? -1 : 1;
        gradient = length > ResidualTolerance ? UnitSlope(offset, length) * sign :
            UnitSlope(new(-tangent.Y, tangent.X), tangent.Length);
        gap = sign * length;
        return true;
    }

    private static BSplineCurve? BuildBoundControlSpline(SketchControlSpline2d binding, BoundPoint[] controls,
        double[] values, Point2d origin)
    {
        Span<Point3d> points = stackalloc Point3d[controls.Length];
        for (var index = 0; index < controls.Length; index++)
        {
            var at = controls[index].At(values).OffsetFrom(origin);
            if (!double.IsFinite(at.Length))
                return null;

            points[index] = new(at.X, at.Y, 0);
        }

        return SketchControlSplineGeometry.Build(binding, points);
    }

    private sealed class ControlSplinePointEquation(BoundPoint point, BoundPoint[] controls, SketchControlSpline2d binding,
        bool along, double fraction, CancellationToken cancellationToken) : IFreeformPointEquation
    {
        private readonly bool _controlsMove = controls.Any(control => control.CanMove);
        private BSplineCurve? _fixedCurve;
        private SketchControlSplineGeometry.SampleSpan[]? _spans;
        private (double Parameter, SplineKnotSide Side)? _fixedParameter;

        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var origin = controls[0].At(values);
            var location = point.At(values).OffsetFrom(origin);
            if (!double.IsFinite(location.Length))
                return double.PositiveInfinity;

            try
            {
                var curve = _fixedCurve ?? BuildBoundControlSpline(binding, controls, values, origin);
                if (curve is null)
                    return double.PositiveInfinity;
                if (!_controlsMove)
                    _fixedCurve = curve;

                return along ? EvaluateAlong(curve, location, jacobian, row, secondRow) :
                    EvaluateIncidence(curve, location, jacobian, row);
            }
            catch (ArithmeticException)
            {
                return double.PositiveInfinity;
            }
        }

        private double EvaluateIncidence(BSplineCurve curve, Vector2d location, ComponentJacobian? jacobian, int row)
        {
            if (!TryMeasureSplineGap(curve, location, out var gap, out var parameter, out var side, out var normal))
                return gap;

            if (jacobian is not null)
            {
                point.AddDerivative(jacobian, row, normal);
                if (_controlsMove)
                {
                    Span<double> basis = stackalloc double[curve.Degree + 1];
                    var start = SketchControlSplineGeometry.ReadBasis(curve, parameter, side, basis);
                    for (var index = 0; index < basis.Length; index++)
                        controls[(start + index) % controls.Length].AddDerivative(jacobian, row, normal * -basis[index]);
                }
            }

            return gap;
        }

        private double EvaluateAlong(BSplineCurve curve, Vector2d location, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            Span<Vector2d> gradients = jacobian is not null && _controlsMove ? stackalloc Vector2d[controls.Length] : [];
            _spans ??= fraction is 0 or 1 ? [] : SketchControlSplineGeometry.GetSamplingSpans(curve);
            var (parameter, side) = _fixedParameter ??
                SketchControlSplineGeometry.GetAlongParameter(curve, _spans, fraction, gradients, cancellationToken);
            if (!_controlsMove)
                _fixedParameter = (parameter, side);

            var (at, tangent) = curve.EvaluateWithDerivative(parameter, side);
            if (jacobian is not null)
            {
                var axis = secondRow ? new Vector2d(0, 1) : new Vector2d(1, 0);
                point.AddDerivative(jacobian, row, axis);
                if (_controlsMove)
                {
                    var speed = secondRow ? tangent.Y : tangent.X;
                    for (var index = 0; index < gradients.Length; index++)
                        controls[index].AddDerivative(jacobian, row, gradients[index] * -speed);

                    Span<double> basis = stackalloc double[curve.Degree + 1];
                    var start = SketchControlSplineGeometry.ReadBasis(curve, parameter, side, basis);
                    for (var index = 0; index < basis.Length; index++)
                        controls[(start + index) % controls.Length].AddDerivative(jacobian, row, axis * -basis[index]);
                }
            }

            return secondRow ? location.Y - at.Y : location.X - at.X;
        }
    }
}
