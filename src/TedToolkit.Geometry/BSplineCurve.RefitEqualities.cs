namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    // Fixed weights make positions and derivatives at supplied parameters linear in the controls.
    private sealed class RefitEqualities
    {
        private const double RankTolerance = 128 * PointQueryRoundoff;
        private readonly List<(double[] Axis, double Residual)> _rows = [];

        public int Count => _rows.Count;

        public RefitEqualities Copy()
        {
            var copy = new RefitEqualities();
            copy._rows.AddRange(_rows);
            return copy;
        }

        public bool TryAdd(double[] row, double residual)
        {
            var scale = 0d;
            foreach (var coefficient in row)
                scale = Math.Max(scale, Math.Abs(coefficient));
            if (!double.IsFinite(scale) || !double.IsFinite(residual))
                throw new ArithmeticException("The refit constraints exceed the finite range.");
            if (scale > 0)
            {
                for (var i = 0; i < row.Length; i++)
                    row[i] /= scale;
                residual /= scale;
            }

            // Reorthogonalize so coincident anchors and locked endpoint rows expose inconsistent targets.
            for (var pass = 0; pass < 2; pass++)
            {
                foreach (var (axis, target) in _rows)
                {
                    var component = Dot(row, axis);
                    AddScaled(row, axis, -component);
                    residual -= component * target;
                }
            }
            var norm = Math.Sqrt(Dot(row, row));
            if (norm <= RankTolerance)
                return Math.Abs(residual) <= RankTolerance;
            for (var i = 0; i < row.Length; i++)
                row[i] /= norm;
            if (!double.IsFinite(residual /= norm))
                throw new ArithmeticException("A fixed point cannot be reached at the available precision.");
            _rows.Add((row, residual));
            return true;
        }

        public double[]? CreateInitialMove(int size)
        {
            if (_rows.All(row => Math.Abs(row.Residual) <= RankTolerance))
                return null;
            var move = new double[size];
            foreach (var (axis, residual) in _rows)
                AddScaled(move, axis, residual);
            return move;
        }

        public void ConstrainMove(RefitNormalEquations system)
        {
            if (_rows.Count == 0)
                return;
            if (_rows.Count <= LuFactorization.MaximumOrder)
                ConstrainInNormalMetric(system);
            // Remove any remaining constraint component from the numerical solve.
            var move = system.RightHandSide;
            foreach (var (axis, _) in _rows)
                AddScaled(move, axis, -Dot(move, axis));
        }

        private void ConstrainInNormalMetric(RefitNormalEquations system)
        {
            // A band solve for each row forms the Schur complement of the equality constraints.
            var schur = new DenseMatrix(_rows.Count, _rows.Count);
            var columns = new double[_rows.Count][];
            var multipliers = new double[_rows.Count];
            for (var j = 0; j < _rows.Count; j++)
            {
                var axis = _rows[j].Axis;
                var column = (double[])axis.Clone();
                if (!system.SolveFactored(column))
                    return;
                columns[j] = column;
                multipliers[j] = Dot(system.RightHandSide, axis);
                for (var i = 0; i <= j; i++)
                    schur[i, j] = schur[j, i] = Dot(_rows[i].Axis, column);
            }
            if (schur.Solve(multipliers, multipliers) == LinearSolveStatus.Success)
                for (var j = 0; j < _rows.Count; j++)
                    AddScaled(system.RightHandSide, columns[j], -multipliers[j]);
        }

        private static double Dot(ReadOnlySpan<double> first, ReadOnlySpan<double> second)
        {
            var dot = 0d;
            for (var i = 0; i < first.Length; i++)
                dot += first[i] * second[i];
            return dot;
        }

        private static void AddScaled(Span<double> destination, ReadOnlySpan<double> source, double scale)
        {
            for (var i = 0; i < destination.Length; i++)
                destination[i] += source[i] * scale;
        }
    }
}
