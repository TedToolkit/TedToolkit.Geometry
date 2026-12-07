// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvRemoveKnot in NL_CrvTool.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Attempts to remove copies of one interior knot from this curve.</summary>
    /// <param name="parameter">The exact knot value, strictly inside the domain.</param>
    /// <param name="tolerance">The finite, nonnegative tolerance for the local deviation estimate at each removal.</param>
    /// <param name="count">The maximum number of copies to remove.</param>
    /// <returns>The resulting curve and number removed. A zero count, missing knot, or rejected first removal returns this instance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The count or tolerance is invalid, or a nonzero request targets a parameter outside the open domain.</exception>
    public (BSplineCurve Curve, int RemovedCount) RemoveKnot(double parameter, double tolerance, int count = 1) =>
        RemoveKnotCore(parameter, tolerance, count, batch: false, out _);

    internal (BSplineCurve Curve, int RemovedCount) RemoveKnotCore(double parameter, double tolerance, int count,
        bool batch, out double controlResidual)
    {
        controlResidual = double.PositiveInfinity;
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (tolerance < 0 || !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (count == 0)
            return (this, 0);
        if (!(DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the curve domain.");

        var span = SplineBasis.FindSpan(_knots, Degree, parameter);
        if (_knots[span] != parameter)
            return (this, 0);

        var multiplicity = CountKnotCopies(parameter, span);
        var atBreak = multiplicity > Degree;
        var limit = atBreak ? 1 : Math.Min(count, multiplicity);
        var first = span - Degree;
        var last = span - multiplicity;
        var rational = _weights.Length != 0;
        // A common power of two keeps homogeneous products within the finite coordinate range.
        var weightPower = rational ? Math.ILogB(_weights.Max()) + 1 : 0;
        var homogeneousTolerance = rational ? tolerance * Math.ScaleB(_weights.Min(), -weightPower) : tolerance;
        var knots = (double[])_knots.Clone();
        var controls = new RemovalControl[_controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = _controlPoints[i];
            var weight = rational ? Math.ScaleB(_weights[i], -weightPower) : 0;
            var numerator = new Vector3d(point.X, point.Y, point.Z);
            if (rational)
            {
                numerator = numerator.Scale(weight);
                if (weight == 0 || (point.X != 0 && numerator.X == 0) ||
                    (point.Y != 0 && numerator.Y == 0) || (point.Z != 0 && numerator.Z == 0))
                    return (this, 0);
            }
            controls[i] = new(numerator, weight, i);
        }

        var scratch = new RemovalControl[Degree + limit + 1];
        var removed = 0;
        for (; removed < limit; removed++)
        {
            if (!TryRemoveCopy(knots.AsSpan(0, knots.Length - removed), controls, scratch,
                first - removed, last + removed, removed, parameter, homogeneousTolerance, weightPower, batch, out controlResidual))
                break;

            var knotIndex = span - removed;
            knots.AsSpan(knotIndex + 1, knots.Length - removed - knotIndex - 1).CopyTo(knots.AsSpan(knotIndex));
        }

        if (removed == 0)
            return (this, 0);

        // The accepted recurrences leave a hole in the middle of the two recovered control runs.
        var middle = (int)((2L * span - multiplicity - Degree) / 2);
        var hole = middle - (removed - 1) / 2;
        var points = new Point3d[controls.Length - removed];
        var weights = rational ? new double[points.Length] : [];
        for (var i = 0; i < points.Length; i++)
        {
            var control = controls[i < hole ? i : i + removed];
            if (control.SourceIndex >= 0)
            {
                points[i] = _controlPoints[control.SourceIndex];
                if (rational)
                    weights[i] = _weights[control.SourceIndex];
            }
            else
            {
                points[i] = rational ? control.Numerator.Divide(control.Weight).AsPoint() : control.Numerator.AsPoint();
                if (rational)
                    weights[i] = Math.ScaleB(control.Weight, weightPower);
            }
        }
        var result = FromControlNet(Degree, points, knots.AsSpan(0, knots.Length - removed), weights);
        if (atBreak && count > 1)
        {
            var (completed, furtherRemoved) = result.RemoveKnot(parameter, tolerance, count - 1);
            return (completed, removed + furtherRemoved);
        }
        return (result, removed);
    }

    private bool TryRemoveCopy(ReadOnlySpan<double> knots, RemovalControl[] controls, Span<RemovalControl> scratch,
        int first, int last, int removed, double parameter, double tolerance, int weightPower, bool batch, out double controlResidual)
    {
        var offset = first - 1;
        var (left, right, leftFactor, rightFactor) = SplineControlNet.RecoverKnotRemovalSides<RemovalControl>(
            knots, Degree, controls.AsSpan(offset), scratch, first, last, removed, parameter, RemovalControl.Recover);

        var fraction = (parameter - knots[left]) / (knots[left + Degree + 1] - knots[left]);
        var recoveredLeft = scratch[left - offset - 1];
        var recoveredRight = scratch[right - offset + 1];
        double error;
        if (right - left < removed)
        {
            controlResidual = recoveredLeft.DistanceTo(recoveredRight);
            double blend;
            if (batch)
            {
                // The multi-knot routine blends the recovered controls using the forward knot ratios.
                blend = SplineControlNet.BatchRemovalBlend(knots, Degree, left, parameter);
                error = controlResidual;
            }
            else
            {
                var leftScaled = leftFactor / 2;
                blend = leftScaled / (leftScaled + rightFactor / 2);
                var maxLeft = SplineBasis.MaximumValue(knots, Degree, left - 1);
                var maxRight = SplineBasis.MaximumValue(knots, Degree, left);
                var influence = Math.Max(blend * leftFactor * maxLeft, (1 - blend) * (1 - fraction) * maxRight);
                error = influence * controlResidual;
            }
            scratch[right - offset + 1] = RemovalControl.Combine(recoveredRight, recoveredLeft, blend);
        }
        else
        {
            var reinserted = RemovalControl.Combine(recoveredRight, recoveredLeft, fraction);
            controlResidual = controls[left].DistanceTo(reinserted);
            error = batch ? controlResidual : SplineBasis.MaximumValue(knots, Degree, left) * controlResidual;
        }

        if (!double.IsFinite(error) || !batch && error > tolerance)
            return false;

        // Validate a full step before publishing any of its controls.
        var rational = _weights.Length != 0;
        if (first > last)
        {
            // A full knot block has two independent endpoint controls.
            // The compacted polygon retains the reconciled endpoint in the right slot.
            var joined = scratch[first - offset];
            if (!joined.CanStore(rational, weightPower))
                return false;
            controls[first] = joined;
            return true;
        }
        for (int i = first, j = last; j - i > removed; i++, j--)
        {
            if (!scratch[i - offset].CanStore(rational, weightPower) ||
                !scratch[j - offset].CanStore(rational, weightPower))
                return false;
        }
        for (int i = first, j = last; j - i > removed; i++, j--)
        {
            controls[i] = scratch[i - offset];
            controls[j] = scratch[j - offset];
        }
        return true;
    }

    internal readonly record struct RemovalControl(Vector3d Numerator, double Weight, int SourceIndex)
    {
        public static RemovalControl Recover(RemovalControl control, RemovalControl neighbor, double width, double distance) =>
            Combine(control, neighbor, width / distance);

        public static RemovalControl Combine(RemovalControl first, RemovalControl second, double fraction)
        {
            var complement = 1 - fraction;
            return new(first.Numerator.Scale(fraction).Add(second.Numerator.Scale(complement)),
                fraction * first.Weight + complement * second.Weight, -1);
        }

        public double DistanceTo(RemovalControl other) =>
            double.Hypot(Numerator.Subtract(other.Numerator).Length, Weight - other.Weight);

        public bool CanStore(bool rational, int weightPower)
        {
            if (!rational)
                return Numerator.IsFinite;

            var weight = Math.ScaleB(Weight, weightPower);
            return double.IsFinite(weight) && weight > 0 && Numerator.Divide(Weight).IsFinite;
        }
    }
}
