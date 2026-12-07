namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double RankTolerance = 1e-7;

    // The strongest pivot keeps the original coordinate indices and avoids amplifying a small
    // derivative just because its column comes first. See SolidCraft sketch/linalg.rs.
    private static JacobianAnalysis AnalyzeJacobian(double[,] matrix, double tolerance = RankTolerance,
        CancellationToken cancellationToken = default)
    {
        var rows = matrix.GetLength(0);
        var columns = matrix.GetLength(1);
        var pivotColumns = new int[Math.Min(rows, columns)];
        var pivoted = new bool[columns];
        var rank = 0;
        while (rank < pivotColumns.Length)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var best = tolerance;
            var bestColumn = -1;
            var bestRow = rank;
            for (var row = rank; row < rows; row++)
            {
                for (var column = 0; column < columns; column++)
                {
                    var magnitude = Math.Abs(matrix[row, column]);
                    if (pivoted[column] || !(magnitude > best))
                        continue;

                    best = magnitude;
                    bestColumn = column;
                    bestRow = row;
                }
            }

            if (bestColumn < 0)
                break;

            var divisor = matrix[bestRow, bestColumn];
            for (var column = 0; column < columns; column++)
            {
                (matrix[rank, column], matrix[bestRow, column]) = (matrix[bestRow, column], matrix[rank, column]);
                matrix[rank, column] /= divisor;
            }

            for (var row = 0; row < rows; row++)
            {
                var factor = matrix[row, bestColumn];
                if (row == rank || factor == 0)
                    continue;

                for (var column = 0; column < columns; column++)
                    matrix[row, column] -= factor * matrix[rank, column];
            }

            pivotColumns[rank++] = bestColumn;
            pivoted[bestColumn] = true;
        }

        var determined = (bool[])pivoted.Clone();
        for (var row = 0; row < rank; row++)
        {
            for (var column = 0; column < columns; column++)
            {
                if (pivoted[column] || Math.Abs(matrix[row, column]) <= tolerance)
                    continue;

                determined[pivotColumns[row]] = false;
                break;
            }
        }

        return new(rank, determined, pivotColumns, pivoted);
    }

    private static JacobianAnalysis? AnalyzeSparseJacobian(SparseJacobianRow[] source, int width, CancellationToken cancellationToken)
    {
        const long MaximumWork = 120_000_000;
        const int MaximumEntries = 500_000;
        var rows = new Dictionary<int, double>[source.Length];
        var entries = 0;
        for (var row = 0; row < rows.Length; row++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (columns, values) = source[row];
            var matching = new Dictionary<int, double>(columns.Length);
            for (var index = 0; index < columns.Length; index++)
                if (values[index] != 0)
                    matching.Add(columns[index], values[index]);
            rows[row] = matching;
            entries += matching.Count;
        }

        var pivots = new int[Math.Min(rows.Length, width)];
        var pivoted = new bool[width];
        long work = 0;
        var rank = 0;
        while (rank < pivots.Length)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (entries > MaximumEntries || work > MaximumWork)
                return null;

            var best = RankTolerance;
            var bestRow = -1;
            var bestColumn = -1;
            for (var row = rank; row < rows.Length; row++)
            {
                work += rows[row].Count + 1;
                foreach (var (column, coefficient) in rows[row])
                {
                    var magnitude = Math.Abs(coefficient);
                    if (magnitude > best || (magnitude == best && row == bestRow && column < bestColumn))
                    {
                        best = magnitude;
                        bestRow = row;
                        bestColumn = column;
                    }
                }
            }
            if (bestRow < 0)
                break;

            (rows[rank], rows[bestRow]) = (rows[bestRow], rows[rank]);
            var chosen = rows[rank];
            var divisor = chosen[bestColumn];
            foreach (var column in chosen.Keys.ToArray())
                chosen[column] /= divisor;
            for (var row = 0; row < rows.Length; row++)
            {
                if (row == rank)
                    continue;
                var current = rows[row];
                var count = current.Count;
                if (!current.Remove(bestColumn, out var factor))
                    continue;
                work += chosen.Count;
                foreach (var (column, slope) in chosen)
                {
                    if (column == bestColumn)
                        continue;
                    var value = current.GetValueOrDefault(column) - factor * slope;
                    if (value == 0)
                        current.Remove(column);
                    else
                        current[column] = value;
                }
                entries += current.Count - count;
                if (entries > MaximumEntries || work > MaximumWork)
                    return null;
            }
            pivots[rank++] = bestColumn;
            pivoted[bestColumn] = true;
        }

        var determined = (bool[])pivoted.Clone();
        for (var row = 0; row < rank; row++)
            foreach (var (column, value) in rows[row])
                if (!pivoted[column] && Math.Abs(value) > RankTolerance)
                {
                    determined[pivots[row]] = false;
                    break;
                }
        return new(rank, determined, pivots, pivoted, rows);
    }

    private static JacobianAnalysis? AnalyzeComponentJacobian(ComponentJacobian jacobian, CancellationToken cancellationToken) =>
        jacobian.SparseRows is { } sparse ? AnalyzeSparseJacobian(sparse, jacobian.ColumnCount, cancellationToken) :
            AnalyzeJacobian(jacobian.Matrix, cancellationToken: cancellationToken);

    private readonly record struct JacobianAnalysis(int Rank, bool[] Determined, int[] PivotColumns, bool[] Pivoted,
        Dictionary<int, double>[]? Sparse = null)
    {
        public double ReducedAt(double[,]? dense, int row, int column) => Sparse is { } sparse
            ? sparse[row].GetValueOrDefault(column) : dense![row, column];

        // Every free column supplies one null vector. Mix scaled vectors so the nearby
        // probe samples coupled freedoms and avoids symmetric cancellation where possible.
        public double[] MixFreeDirections(double[,]? reduced)
        {
            var direction = new double[Pivoted.Length];
            var freeIndex = 0;
            for (var column = 0; column < direction.Length; column++)
            {
                if (Pivoted[column])
                    continue;

                var peak = 1d;
                for (var row = 0; row < Rank; row++)
                    peak = Math.Max(peak, Math.Abs(ReducedAt(reduced, row, column)));

                const double GoldenFraction = 0.618_033_988_749_895;
                var phase = ++freeIndex * GoldenFraction;
                var weight = (1 + 0.5 * (phase - Math.Floor(phase))) / peak;
                direction[column] += weight;
                for (var row = 0; row < Rank; row++)
                    direction[PivotColumns[row]] -= ReducedAt(reduced, row, column) * weight;
            }

            return direction;
        }
    }
}
