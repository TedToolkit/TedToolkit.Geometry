// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded numerical solve in SolidCraft's crates/sketch/src/wire_solve.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class WireWorkBudget
    {
        private long _remaining = 4_000_000_000;

        public bool Spend(long operations)
        {
            if (operations > _remaining)
                return false;
            _remaining -= operations;
            return true;
        }
    }

    private readonly record struct WireHold(int Slot, Point3d Position);

    private static double[]? FitWireGroup(WireGroup group, Point3d[] starts, int[] slots, WireWorkBudget budget,
        CancellationToken cancellationToken, out bool outOfWork, int preferredSlot = -1)
    {
        const int MaximumIterations = 200;
        const int StallWindow = 20;
        const double TargetTolerance = 1e-10;
        var width = group.FreeRoots.Count * 3;
        var pose = new double[width];
        foreach (var root in group.FreeRoots)
        {
            var offset = 3 * slots[root];
            var point = starts[root];
            (pose[offset], pose[offset + 1], pose[offset + 2]) = (point.X, point.Y, point.Z);
        }

        WireHold? hold = preferredSlot >= 0 ? new(preferredSlot, WirePositionAt(pose, preferredSlot)) : null;
        var size = WireGroupSize(group, starts);
        var current = WireCost(group, starts, pose, slots, cancellationToken, hold);
        var damping = 1e-3;
        var nudges = 0;
        var history = new Queue<double>();
        var trial = new double[width];
        outOfWork = false;
        for (var iteration = 0; iteration < MaximumIterations && current.Peak >= TargetTolerance; iteration++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (history.Count == StallWindow && history.TryDequeue(out var previous) &&
                previous - current.Sum <= 1e-5 * previous && current.Peak > 1e-4 && double.IsFinite(current.Sum))
                break;
            history.Enqueue(current.Sum);

            if (!budget.Spend((long)width * width + (long)group.Rows * ConstraintDual.DerivativeCount * ConstraintDual.DerivativeCount))
                return BudgetLimit(current.Peak, pose, out outOfWork);

            var normal = new double[width, width];
            var gradient = new double[width];
            FillWireJacobians(group, starts, pose, slots, normal, gradient, jacobian: null, cancellationToken);
            if (hold is { } target)
                AddWireHoldToNormal(target, pose, normal, gradient);
            var curvature = 1e-12;
            for (var column = 0; column < width; column++)
                curvature = Math.Max(curvature, normal[column, column]);

            var improved = false;
            var reach = Math.Max(0.05 * size, 2 * current.LinearPeak);
            for (var attempt = 0; attempt < 12 && double.IsFinite(current.Sum); attempt++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!budget.Spend((long)width * width * (width + 2) / 2 + group.Rows))
                    return BudgetLimit(current.Peak, pose, out outOfWork);

                var matrix = (double[,])normal.Clone();
                for (var column = 0; column < width; column++)
                    matrix[column, column] += damping * curvature;

                var step = (double[])gradient.Clone();
                Eliminate(matrix, step, cancellationToken);
                if (ApplyWireStep(pose, step, reach, trial))
                {
                    var candidate = WireCost(group, starts, trial, slots, cancellationToken, hold);
                    if (candidate.Sum < current.Sum)
                    {
                        (pose, trial) = (trial, pose);
                        current = candidate;
                        damping = Math.Max(1e-12, damping / 3);
                        improved = true;
                        break;
                    }
                }

                damping *= 4;
            }

            if (improved)
                continue;
            if (hold.HasValue || current.Peak <= WireAcceptance || nudges == 3 ||
                !NudgeWireGroup(group, starts, pose, slots, nudges++, cancellationToken))
                break;

            current = WireCost(group, starts, pose, slots, cancellationToken, hold);
            history.Clear();
            damping = 1e-3;
        }

        return pose;

        static double[]? BudgetLimit(double largest, double[] pose, out bool outOfWork)
        {
            outOfWork = largest > WireAcceptance;
            return outOfWork ? null : pose;
        }
    }

    private static void AddWireHoldToNormal(WireHold target, double[] pose, double[,] normal, double[] gradient)
    {
        var offset = 3 * target.Slot;
        var change = WireOffset(target.Position, WirePositionAt(pose, target.Slot));
        normal[offset, offset]++;
        normal[offset + 1, offset + 1]++;
        normal[offset + 2, offset + 2]++;
        gradient[offset] += change.X;
        gradient[offset + 1] += change.Y;
        gradient[offset + 2] += change.Z;
    }

    private static bool ApplyWireStep(double[] pose, double[] step, double reach, double[] trial)
    {
        var longest = 0d;
        for (var slot = 0; slot < step.Length / 3; slot++)
            longest = Math.Max(longest, WireOffset(WirePositionAt(step, slot), default).Length);
        if (!double.IsFinite(longest))
            return false;

        var scale = longest > reach ? reach / longest : 1;
        for (var index = 0; index < pose.Length; index++)
            trial[index] = pose[index] + step[index] * scale;
        for (var slot = 0; slot < step.Length / 3; slot++)
            if (!IsWirePosition(WirePositionAt(trial, slot)))
                return false;

        return true;
    }

    private static bool NudgeWireGroup(WireGroup group, Point3d[] starts, double[] pose, int[] slots, int round,
        CancellationToken cancellationToken)
    {
        var moved = false;
        foreach (var equation in group.Equations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (WireResidual(equation, starts, pose, slots) <= WireAcceptance)
                continue;

            var size = double.PositiveInfinity;
            for (var index = 1; index < equation.Operands.Length; index++)
            {
                var distance = WireOffset(ReadWirePoint(equation.Operands[index], starts, pose, slots),
                    ReadWirePoint(equation.Operands[index - 1], starts, pose, slots)).Length;
                if (distance > WireMinimumSegmentLength)
                    size = Math.Min(size, distance);
            }

            foreach (var root in equation.FitPoints.Distinct())
            {
                if (slots[root] < 0)
                    continue;

                for (var axis = 0; axis < 3; axis++)
                {
                    var index = 3 * slots[root] + axis;
                    var phase = (index + 7 * round + 1) * 0.618_033_988_749_895;
                    pose[index] += 1e-3 * (double.IsFinite(size) ? size : 1) * (phase - Math.Floor(phase) - 0.5);
                }

                moved = true;
            }
        }

        return moved;
    }

    private static double WireGroupSize(WireGroup group, Point3d[] starts)
    {
        var minimum = new Point3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        var maximum = new Point3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
        foreach (var equation in group.Equations)
        {
            foreach (var operand in equation.Operands)
            {
                var point = operand.At(starts);
                minimum = new(Math.Min(minimum.X, point.X), Math.Min(minimum.Y, point.Y), Math.Min(minimum.Z, point.Z));
                maximum = new(Math.Max(maximum.X, point.X), Math.Max(maximum.Y, point.Y), Math.Max(maximum.Z, point.Z));
            }
        }

        return Math.Max(1, WireOffset(maximum, minimum).Length);
    }

    private static (double Sum, double Peak, double LinearPeak) WireCost(WireGroup group, Point3d[] starts,
        double[] pose, int[] slots, CancellationToken cancellationToken, WireHold? hold)
    {
        var sum = 0d;
        var peak = 0d;
        var linearPeak = 0d;
        Span<ConstraintReal> rows = stackalloc ConstraintReal[6];
        foreach (var equation in group.Equations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            FillWireResidual(equation, starts, pose, slots, rows);
            foreach (var row in rows[..equation.RowCount])
            {
                if (!double.IsFinite(row.Value))
                    return (double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
                sum += row.Value * row.Value;
                peak = Math.Max(peak, Math.Abs(row.Value));
                if (!equation.LimitsStepBySize)
                    linearPeak = Math.Max(linearPeak, Math.Abs(row.Value));
            }
        }

        if (hold is { } target)
        {
            var change = WireOffset(target.Position, WirePositionAt(pose, target.Slot));
            sum += change.LengthSquared;
            peak = Math.Max(peak, Math.Max(Math.Abs(change.X), Math.Max(Math.Abs(change.Y), Math.Abs(change.Z))));
            linearPeak = Math.Max(linearPeak, change.Length);
        }

        return (sum, peak, linearPeak);
    }

    private static double WireResidual(WireRelation equation, Point3d[] starts, ReadOnlySpan<double> pose, ReadOnlySpan<int> slots)
    {
        Span<ConstraintReal> rows = stackalloc ConstraintReal[6];
        FillWireResidual(equation, starts, pose, slots, rows);
        var peak = 0d;
        foreach (var row in rows[..equation.RowCount])
        {
            if (!double.IsFinite(row.Value))
                return double.PositiveInfinity;
            peak = Math.Max(peak, Math.Abs(row.Value));
        }

        return peak;
    }

    private static void FillWireResidual(WireRelation equation, Point3d[] starts,
        ReadOnlySpan<double> pose, ReadOnlySpan<int> slots, Span<ConstraintReal> rows)
    {
        Span<ConstraintVector3d<ConstraintReal>> points = stackalloc ConstraintVector3d<ConstraintReal>[6];
        for (var index = 0; index < equation.Operands.Length; index++)
            points[index] = ConstraintVector3d<ConstraintReal>.Constant(ReadWirePoint(equation.Operands[index], starts, pose, slots));

        WriteWireRows(equation.Constraint, points[..equation.Operands.Length], rows);
    }

    private static Point3d ReadWirePoint(WireOperand operand, Point3d[] starts, ReadOnlySpan<double> pose, ReadOnlySpan<int> slots) =>
        operand.IsFitPoint && !slots.IsEmpty && slots[operand.Point] >= 0 ? WirePositionAt(pose, slots[operand.Point]) : operand.At(starts);

    private static int? CountWireRank(WireGroup group, Point3d[] starts, double[] pose, int[] slots,
        WireWorkBudget budget, CancellationToken cancellationToken)
    {
        var width = pose.Length;
        if (!budget.Spend((long)group.Rows * width * (1 + 2L * Math.Min(width, group.Rows))))
            return null;

        var matrix = new double[group.Rows, width];
        FillWireJacobians(group, starts, pose, slots, normal: null, gradient: null, matrix, cancellationToken);
        return AnalyzeJacobian(matrix, 1e-8, cancellationToken).Rank;
    }

    private static void FillWireJacobians(WireGroup group, Point3d[] starts, double[] pose, int[] slots,
        double[,]? normal, double[]? gradient, double[,]? jacobian, CancellationToken cancellationToken)
    {
        Span<int> variables = stackalloc int[6];
        Span<ConstraintVector3d<ConstraintDual>> points = stackalloc ConstraintVector3d<ConstraintDual>[6];
        Span<ConstraintDual> residuals = stackalloc ConstraintDual[6];
        var rowOffset = 0;
        foreach (var equation in group.Equations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var count = SeedWireDerivatives(equation, starts, pose, slots, variables, points);
            WriteWireRows(equation.Constraint, points[..equation.Operands.Length], residuals);
            for (var row = 0; row < equation.RowCount; row++)
            {
                var residual = residuals[row];
                for (var index = 0; index < count * 3; index++)
                {
                    var derivative = residual.GetDerivative(index);
                    if (derivative == 0)
                        continue;

                    var column = 3 * variables[index / 3] + index % 3;
                    if (jacobian is not null)
                        jacobian[rowOffset + row, column] = derivative;
                    if (normal is null || gradient is null)
                        continue;

                    gradient[column] -= derivative * residual.Value;
                    for (var other = 0; other < count * 3; other++)
                        normal[column, 3 * variables[other / 3] + other % 3] += derivative * residual.GetDerivative(other);
                }
            }

            rowOffset += equation.RowCount;
        }
    }

    private static int SeedWireDerivatives(WireRelation equation, Point3d[] starts, double[] pose, int[] slots,
        Span<int> variables, Span<ConstraintVector3d<ConstraintDual>> points)
    {
        var count = 0;
        for (var index = 0; index < equation.Operands.Length; index++)
        {
            var operand = equation.Operands[index];
            var slot = operand.IsFitPoint ? slots[operand.Point] : -1;
            var point = ReadWirePoint(operand, starts, pose, slots);
            if (slot < 0)
            {
                points[index] = ConstraintVector3d<ConstraintDual>.Constant(point);
                continue;
            }

            var localIndex = variables[..count].IndexOf(slot);
            if (localIndex < 0)
            {
                localIndex = count;
                variables[count++] = slot;
            }

            var axis = localIndex * 3;
            points[index] = new(ConstraintDual.Variable(point.X, axis), ConstraintDual.Variable(point.Y, axis + 1),
                ConstraintDual.Variable(point.Z, axis + 2));
        }

        return count;
    }
}
