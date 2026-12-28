namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    // A pair solver samples the same two Bezier hulls at many parameters. Only the
    // basis varies. Keep the three normalized control rows local to that solve.
    internal sealed class PairJetEvaluator(BSplineCurve curve)
    {
        private HomogeneousControl[]? _rows;
        private ControlNetScale _scale;
        private int _widthPower;

        internal CurveDerivatives3d Evaluate(double parameter)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            var side = parameter == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var degree = curve.Degree;
            var count = degree + 1;
            if (degree > 16 || curve._controlPoints.Length != count)
            {
                var position = curve.EvaluateDerivatives(parameter, derivatives, side);
                return new(position, derivatives[0], derivatives[1]);
            }

            var point = curve.Evaluate(parameter, side);
            var order = Math.Min(2, degree);
            var length = count * (order + 1);
            if (_rows is null)
            {
                _scale = ControlNetScale.Create(curve._controlPoints, curve._weights);
                _widthPower = Math.ILogB(curve._knots[degree + 1] - curve._knots[degree]);
                var rows = new HomogeneousControl[length];
                InitializeControls(curve._controlPoints, curve._weights, _scale, rows.AsSpan(0, count));
                for (var k = 1; k <= order; k++)
                {
                    var row = rows.AsSpan(k * count, count);
                    rows.AsSpan((k - 1) * count, count).CopyTo(row);
                    curve.DifferentiateControls(0, _widthPower, k, row);
                }
                _rows = rows;
            }

            Span<double> basis = stackalloc double[length];
            SplineBasis.EvaluateDegreeRows(curve._knots, parameter, degree, degree, degree - order, basis);
            Span<HomogeneousControl> values = stackalloc HomogeneousControl[order + 1];
            for (var k = 0; k <= order; k++)
                values[k] = SumRow(basis.Slice(k * count, count - k), _rows.AsSpan(k * count, count));
            var rational = curve._weights.Length != 0;
            RestoreDerivatives(values, derivatives, rational ? 2 : order, _widthPower, _scale, rational, extrapolate: false);
            return new(point, derivatives[0], derivatives[1]);
        }
    }
}
