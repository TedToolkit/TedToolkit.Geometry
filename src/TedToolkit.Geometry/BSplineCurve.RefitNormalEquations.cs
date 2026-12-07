namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    // The B-spline basis couples at most degree + 1 neighboring controls.
    internal sealed class RefitNormalEquations
    {
        private readonly int _bandwidth;
        private readonly int _stride;
        private readonly double[] _band;

        public RefitNormalEquations(int size, int bandwidth)
        {
            _bandwidth = bandwidth;
            _stride = bandwidth + 1;
            _band = new double[checked(size * _stride)];
            RightHandSide = new double[size];
        }

        public double[] RightHandSide { get; }

        public void Clear()
        {
            Array.Clear(_band);
            Array.Clear(RightHandSide);
        }

        public void Add(int row, int column, double value) => _band[row * _stride + row - column] += value;

        public bool TrySolve(bool stabilize = true) => TryFactor(stabilize) && SolveFactored(RightHandSide);

        public bool TryFactor(bool stabilize)
        {
            var size = RightHandSide.Length;
            var diagonal = 0.0;
            for (var row = 0; row < size; row++)
                diagonal = Math.Max(diagonal, _band[row * _stride]);
            if (!(diagonal > 0 && double.IsFinite(diagonal)))
                return false;

            // A small diagonal term stabilizes directions with little or no sampled information.
            var regularization = stabilize ? diagonal * 1e-12 : 0;
            for (var row = 0; row < size; row++)
            {
                var rowStart = row * _stride;
                var first = Math.Max(0, row - _bandwidth);
                for (var column = first; column < row; column++)
                {
                    var columnStart = column * _stride;
                    var value = _band[rowStart + row - column];
                    for (var k = first; k < column; k++)
                        value -= _band[rowStart + row - k] * _band[columnStart + column - k];
                    _band[rowStart + row - column] = value / _band[columnStart];
                }
                var remaining = _band[rowStart] + regularization;
                for (var column = first; column < row; column++)
                {
                    var value = _band[rowStart + row - column];
                    remaining -= value * value;
                }
                if (!(remaining > 0 && double.IsFinite(remaining)))
                    return false;
                _band[rowStart] = Math.Sqrt(remaining);
            }

            return true;
        }

        public bool SolveFactored(Span<double> values)
        {
            var size = RightHandSide.Length;
            for (var row = 0; row < size; row++)
            {
                var rowStart = row * _stride;
                var first = Math.Max(0, row - _bandwidth);
                var value = values[row];
                for (var column = first; column < row; column++)
                    value -= _band[rowStart + row - column] * values[column];
                values[row] = value / _band[rowStart];
            }
            for (var row = size - 1; row >= 0; row--)
            {
                var last = Math.Min(size - 1, row + _bandwidth);
                var value = values[row];
                for (var column = row + 1; column <= last; column++)
                    value -= _band[column * _stride + column - row] * values[column];
                values[row] = value / _band[row * _stride];
                if (!double.IsFinite(values[row]))
                    return false;
            }
            return true;
        }
    }
}
