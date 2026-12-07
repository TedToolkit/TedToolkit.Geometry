namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private enum ResidualFamily
    {
        Distance,
        Arc,
        Ellipse,
        Segment,
        PointCurve,
        CurvePair,
        CurveContinuity,
        PatternPoint,
        Linear,
    }

    private readonly record struct ResidualBlock(ResidualFamily Family, int FirstRow, int RowCount, int[] Columns,
        SketchConstraintRef2d? Owner, bool ReadsExactConflict);

    private sealed class ResidualComponent
    {
        public List<int> Columns { get; } = [];
        public List<ResidualBlock> Blocks { get; } = [];
        public int RowCount { get; set; }
        public bool ReadsExactConflict { get; set; }
    }

    // Group by free-variable support as SolidCraft's sketch/solver.rs does. A zero derivative
    // at the starting pose does not remove the corresponding edge in the support graph.
    private static List<ResidualComponent> BuildComponents(List<ResidualBlock> blocks, int coordinateCount,
        CancellationToken cancellationToken, out List<ResidualBlock> constants, (int X, int Y)? targetColumns = null)
    {
        var groups = new CoordinateGroups(coordinateCount);
        if (targetColumns is { X: >= 0, Y: >= 0 } target)
            groups.Join(target.X, target.Y);

        foreach (var block in blocks)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var index = 1; index < block.Columns.Length; index++)
                groups.Join(block.Columns[0], block.Columns[index]);
        }

        var components = new List<ResidualComponent>();
        var byRoot = new ResidualComponent?[coordinateCount];
        for (var column = 0; column < coordinateCount; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var root = groups.GetCoordinate(column).Root;
            var component = byRoot[root];
            if (component is null)
            {
                component = new();
                byRoot[root] = component;
                components.Add(component);
            }

            component.Columns.Add(column);
        }

        constants = [];
        foreach (var block in blocks)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (block.Columns.Length == 0)
            {
                constants.Add(block);
                continue;
            }

            var component = byRoot[groups.GetCoordinate(block.Columns[0]).Root]!;
            component.Blocks.Add(block);
            component.RowCount += block.RowCount;
            component.ReadsExactConflict |= block.ReadsExactConflict;
        }

        return components;
    }

    private sealed class ComponentJacobian
    {
        private readonly List<int> _columns;
        private readonly int[] _localColumns;
        private readonly double[,]? _dense;
        private SparseNormalStep? _sparseStep;

        public ComponentJacobian(ResidualComponent component, int[] localColumns, int rows, bool allowSparse = false,
            PreferredSegmentLength[]? holds = null)
        {
            _columns = component.Columns;
            _localColumns = localColumns;
            for (var index = 0; index < _columns.Count; index++)
                _localColumns[_columns[index]] = index;
            if (!allowSparse || (_columns.Count <= MaximumDenseCoordinates && rows <= MaximumDenseRows))
            {
                _dense = new double[rows, _columns.Count];
                return;
            }

            var sparse = new SparseJacobianRow[rows];
            var row = 0;
            foreach (var block in component.Blocks)
            {
                var support = block.Columns.Select(LocalColumn).ToArray();
                Array.Sort(support);
                for (var index = 0; index < block.RowCount; index++)
                    sparse[row++] = new(support, new double[support.Length]);
            }
            if (holds is not null)
                foreach (var hold in holds)
                {
                    var segment = hold.Segment;
                    int[] operands = [segment.Start.X.Column, segment.Start.Y.Column, segment.End.X.Column, segment.End.Y.Column];
                    var support = operands.Where(column => column >= 0).Select(LocalColumn).Distinct().Order().ToArray();
                    sparse[row++] = new(support, new double[support.Length]);
                }
            SparseRows = sparse;
        }

        public double[,] Matrix => _dense ?? throw new InvalidOperationException("The Jacobian uses sparse storage.");
        public double[,]? Dense => _dense;
        public SparseJacobianRow[]? SparseRows { get; }
        public int ColumnCount => _columns.Count;
        public bool ExceededStepBudget { get; private set; }
        public bool ExceededRecoveryBudget => _sparseStep?.ExceededRecoveryBudget == true;

        public int LocalColumn(int column) => column < 0 ? -1 : _localColumns[column];

        public void Add(int row, int column, double derivative)
        {
            if (_dense is { } dense)
                dense[row, _localColumns[column]] += derivative;
            else if (derivative != 0)
            {
                var sparse = SparseRows![row];
                sparse.Values[Array.BinarySearch(sparse.Columns, _localColumns[column])] += derivative;
            }
        }

        public void Clear()
        {
            if (_dense is { } dense)
                Array.Clear(dense);
            else
                foreach (var row in SparseRows!)
                    Array.Clear(row.Values);
        }

        public double[]? DampedMove(double[] residuals, double damping, double[]? weights, CancellationToken cancellationToken,
            DenseRecoveryWork? recovery = null)
        {
            if (_dense is { } dense)
                return DenseDampedStep(dense, residuals, damping, weights, cancellationToken);
            if (ExceededStepBudget)
                return null;
            _sparseStep ??= SparseNormalStep.TryCreate(_columns.Count, SparseRows!, cancellationToken);
            if (_sparseStep is null)
            {
                ExceededStepBudget = true;
                return null;
            }
            return _sparseStep.Solve(SparseRows!, residuals, damping, weights, cancellationToken, recovery);
        }

        public double LargestNormalDiagonal()
        {
            var diagonal = new double[_columns.Count];
            if (_dense is { } dense)
            {
                for (var row = 0; row < dense.GetLength(0); row++)
                    for (var column = 0; column < diagonal.Length; column++)
                        diagonal[column] += dense[row, column] * dense[row, column];
            }
            else
            {
                foreach (var row in SparseRows!)
                    for (var entry = 0; entry < row.Columns.Length; entry++)
                        diagonal[row.Columns[entry]] += row.Values[entry] * row.Values[entry];
            }
            return diagonal.Max();
        }

        public void Release()
        {
            foreach (var column in _columns)
                _localColumns[column] = -1;
        }
    }

    internal readonly record struct SparseJacobianRow(int[] Columns, double[] Values);
}
