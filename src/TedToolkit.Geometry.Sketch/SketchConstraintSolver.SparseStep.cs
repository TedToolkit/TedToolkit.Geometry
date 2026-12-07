// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sparse damped normal solve from SolidCraft's crates/sketch/src/sparse.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    internal sealed class DenseRecoveryWork
    {
        private long _remaining = 64_000_000;
        public bool Exhausted { get; private set; }

        public bool TrySpend(long work)
        {
            if (Exhausted || work > _remaining)
            {
                Exhausted = true;
                return false;
            }
            _remaining -= work;
            return true;
        }
    }

    internal sealed class SparseNormalStep
    {
        private const int MaximumFill = 500_000;
        private const long MaximumSymbolicWork = 12_000_000;
        private readonly int[] _order;
        private readonly int[] _position;
        private readonly int[][] _below;
        private readonly List<(int Column, int Index)>[] _earlier;
        private readonly int[] _starts;
        private readonly int[][] _rowSlots;
        private readonly double[] _normal;
        private readonly double[] _factor;
        private readonly double[] _work;
        private readonly double[] _right;
        private readonly double[] _triangularRight;
        private double[,]? _denseNormal;
        private readonly DenseRecoveryWork _localRecovery = new();

        private SparseNormalStep(int[] order, int[] position, int[][] below, int[] starts,
            List<(int Column, int Index)>[] earlier, int[][] rowSlots)
        {
            _order = order;
            _position = position;
            _below = below;
            _starts = starts;
            _earlier = earlier;
            _rowSlots = rowSlots;
            _normal = new double[starts[^1]];
            _factor = new double[_normal.Length];
            _work = new double[order.Length];
            _right = new double[order.Length];
            _triangularRight = new double[order.Length];
        }

        public bool ExceededRecoveryBudget { get; private set; }

        public static SparseNormalStep? TryCreate(int width, SparseJacobianRow[] rows, CancellationToken cancellationToken)
        {
            var graph = new HashSet<int>[width];
            for (var index = 0; index < width; index++)
                graph[index] = [];
            long work = 0;
            foreach (var row in rows)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var columns = row.Columns;
                work += (long)columns.Length * columns.Length;
                if (work > MaximumSymbolicWork)
                    return null;
                for (var left = 0; left < columns.Length; left++)
                    for (var right = left + 1; right < columns.Length; right++)
                    {
                        graph[columns[left]].Add(columns[right]);
                        graph[columns[right]].Add(columns[left]);
                    }
            }

            var queue = new PriorityQueue<int, (int Degree, int Column)>();
            for (var index = 0; index < width; index++)
                queue.Enqueue(index, (graph[index].Count, index));
            var order = new int[width];
            var position = new int[width];
            Array.Fill(position, -1);
            var below = new int[width][];
            var starts = new int[width + 1];
            for (var step = 0; step < width; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int eliminated;
                (int Degree, int Column) priority;
                do
                {
                    if (!queue.TryDequeue(out eliminated, out priority))
                        throw new InvalidOperationException("The symbolic factor has an unordered column.");
                } while (position[eliminated] >= 0 || graph[eliminated].Count != priority.Degree);

                var neighbours = graph[eliminated].ToArray();
                work += (long)neighbours.Length * neighbours.Length;
                starts[step + 1] = starts[step] + neighbours.Length + 1;
                if (work > MaximumSymbolicWork || starts[step + 1] > MaximumFill)
                    return null;

                order[step] = eliminated;
                position[eliminated] = step;
                below[step] = neighbours;
                foreach (var neighbour in neighbours)
                {
                    var edges = graph[neighbour];
                    var before = edges.Count;
                    edges.Remove(eliminated);
                    foreach (var other in neighbours)
                        if (other != neighbour)
                            edges.Add(other);
                    if (edges.Count != before)
                        queue.Enqueue(neighbour, (edges.Count, neighbour));
                }
                graph[eliminated].Clear();
            }

            var earlier = new List<(int, int)>[width];
            var slots = new Dictionary<int, int>(starts[^1]);
            for (var index = 0; index < width; index++)
                earlier[index] = [];
            for (var col = 0; col < width; col++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var indices = below[col];
                for (var index = 0; index < indices.Length; index++)
                    indices[index] = position[indices[index]];
                Array.Sort(indices);

                slots.Add(col * width + col, starts[col]);
                for (var index = 0; index < indices.Length; index++)
                {
                    var row = indices[index];
                    slots.Add(col * width + row, starts[col] + 1 + index);
                    earlier[row].Add((col, index));
                }
            }

            var rowSlots = new int[rows.Length][];
            for (var row = 0; row < rows.Length; row++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var columns = rows[row].Columns;
                var indices = new int[columns.Length * (columns.Length + 1) / 2];
                var slot = 0;
                for (var left = 0; left < columns.Length; left++)
                    for (var right = 0; right <= left; right++)
                    {
                        var a = position[columns[left]];
                        var b = position[columns[right]];
                        indices[slot++] = slots[Math.Min(a, b) * width + Math.Max(a, b)];
                    }
                rowSlots[row] = indices;
            }
            return new(order, position, below, starts, earlier, rowSlots);
        }

        public double[]? Solve(SparseJacobianRow[] rows, double[] residuals, double damping, double[]? weights,
            CancellationToken cancellationToken, DenseRecoveryWork? recovery = null)
        {
            Array.Clear(_normal);
            Array.Clear(_right);
            for (var row = 0; row < rows.Length; row++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (columns, values) = rows[row];
                var slot = 0;
                for (var left = 0; left < columns.Length; left++)
                {
                    var slope = values[left];
                    _right[_position[columns[left]]] -= slope * residuals[row];
                    for (var right = 0; right <= left; right++)
                        _normal[_rowSlots[row][slot++]] += slope * values[right];
                }
            }

            return TryCholesky(damping, weights, cancellationToken) ??
                RetryWithPivoting(damping, weights, recovery ?? _localRecovery, cancellationToken);
        }

        private double[]? TryCholesky(double damping, double[]? weights, CancellationToken cancellationToken)
        {
            for (var col = 0; col < _order.Length; col++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = _starts[col];
                var below = _below[col];
                for (var index = 0; index < below.Length; index++)
                    _work[below[index]] = _normal[start + 1 + index];
                var diagonal = _normal[start] + damping * (weights?[_order[col]] ?? 1);
                var pivot = diagonal;
                foreach (var (earlier, index) in _earlier[col])
                {
                    var offset = _starts[earlier] + 1;
                    var multiplier = _factor[offset + index];
                    pivot -= multiplier * multiplier;
                    var previous = _below[earlier];
                    for (var rest = index + 1; rest < previous.Length; rest++)
                        _work[previous[rest]] -= _factor[offset + rest] * multiplier;
                }
                if (!(pivot > 1e-15 * Math.Abs(diagonal)) || !double.IsFinite(pivot))
                    return null;

                var root = Math.Sqrt(pivot);
                _factor[start] = root;
                for (var index = 0; index < below.Length; index++)
                    _factor[start + 1 + index] = _work[below[index]] / root;
            }

            // The assembled right-hand side is also needed if a triangular solve overflows.
            _right.CopyTo(_triangularRight, 0);
            for (var col = 0; col < _order.Length; col++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = _starts[col];
                var value = _triangularRight[col] /= _factor[start];
                var below = _below[col];
                for (var index = 0; index < below.Length; index++)
                    _triangularRight[below[index]] -= _factor[start + 1 + index] * value;
            }
            var result = new double[_order.Length];
            for (var col = _order.Length - 1; col >= 0; col--)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = _starts[col];
                var value = _triangularRight[col];
                var below = _below[col];
                for (var index = 0; index < below.Length; index++)
                    value -= _factor[start + 1 + index] * _triangularRight[below[index]];
                value /= _factor[start];
                if (!double.IsFinite(value))
                    return null;
                _triangularRight[col] = result[_order[col]] = value;
            }
            return result;
        }

        private double[]? RetryWithPivoting(double damping, double[]? weights, DenseRecoveryWork recovery,
            CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var size = _order.Length;
            // Charge the dense scans and substitution before allocating a square workspace.
            if (!Spend((long)size * size))
                return null;

            var normal = _denseNormal ??= new double[size, size];
            Array.Clear(normal);
            var right = new double[size];
            for (var index = 0; index < size; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var column = _order[index];
                var start = _starts[index];
                right[column] = _right[index];
                normal[column, column] = _normal[start] + damping * (weights?[column] ?? 1);
                if (!double.IsFinite(right[column]) || !double.IsFinite(normal[column, column]))
                    return null;
                var below = _below[index];
                for (var entry = 0; entry < below.Length; entry++)
                {
                    var row = _order[below[entry]];
                    var value = _normal[start + 1 + entry];
                    if (!double.IsFinite(value))
                        return null;
                    normal[row, column] = normal[column, row] = value;
                }
            }

            // Dense partial pivoting uses the same assembled matrix and damping as the rejected factor.
            for (var column = 0; column < size; column++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var selected = column;
                var largest = Math.Abs(normal[column, column]);
                for (var row = column + 1; row < size; row++)
                {
                    var candidate = Math.Abs(normal[row, column]);
                    if (candidate > largest)
                    {
                        largest = candidate;
                        selected = row;
                    }
                }
                if (!(largest > 1e-300) || !double.IsFinite(largest))
                    return null;
                if (selected != column)
                {
                    for (var entry = column; entry < size; entry++)
                        (normal[column, entry], normal[selected, entry]) = (normal[selected, entry], normal[column, entry]);
                    (right[column], right[selected]) = (right[selected], right[column]);
                }

                var pivot = normal[column, column];
                for (var row = column + 1; row < size; row++)
                {
                    var multiplier = normal[row, column] / pivot;
                    if (multiplier == 0)
                        continue;
                    if (!Spend(size - column))
                        return null;
                    for (var entry = column + 1; entry < size; entry++)
                        normal[row, entry] -= multiplier * normal[column, entry];
                    right[row] -= multiplier * right[column];
                }
            }

            for (var column = size - 1; column >= 0; column--)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var value = right[column];
                for (var entry = column + 1; entry < size; entry++)
                    value -= normal[column, entry] * right[entry];
                value /= normal[column, column];
                if (!double.IsFinite(value))
                    return null;
                right[column] = value;
            }
            return right;

            bool Spend(long work)
            {
                var allowed = recovery.TrySpend(work);
                ExceededRecoveryBudget |= !allowed;
                return allowed;
            }
        }
    }
}
