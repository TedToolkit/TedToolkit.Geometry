// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvRemoveKnot, N_CrvReduceDegreeOnce, and N_BezReduceDegree in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Attempts to remove copies of one interior knot within a Cartesian deviation budget.</summary>
    /// <param name="parameter">The exact finite knot parameter, strictly inside the active domain.</param>
    /// <param name="tolerance">The finite, nonnegative model-space deviation allowed from this curve.</param>
    /// <param name="count">The maximum number of copies to remove.</param>
    /// <returns>The last verified curve and the number of removed copies. Zero removals return this instance.</returns>
    /// <remarks>
    /// The bound is checked against the source at corresponding parameters, including both sides of a break.
    /// A step is skipped when the deviation bound or preservation of a projection pole cannot be established.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The count, tolerance, or parameter for a nonzero removal is invalid.</exception>
    public (HomogeneousBSplineCurve Curve, int RemovedCount) RemoveKnot(double parameter, double tolerance, int count = 1)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        ValidateReductionTolerance(tolerance);
        if (count == 0)
            return (this, 0);
        if (!(DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the curve domain.");

        var current = this;
        var removed = 0;
        try
        {
            while (removed < count && current.RecoverWithoutKnot(parameter, batch: false, out _) is { } candidate && FitsDeviation(candidate, tolerance))
            {
                current = candidate;
                removed++;
            }
        }
        catch (ArithmeticException)
        {
            // A candidate outside the representable range leaves the last verified curve available.
        }
        return (current, removed);
    }

    /// <summary>Reduces the degree while bounding Cartesian deviation at corresponding parameters.</summary>
    /// <param name="tolerance">The finite, nonnegative model-space deviation allowed from this curve.</param>
    /// <param name="asFarAsPossible">Whether to attempt further reductions down to degree one. Repeated mode requires a positive budget.</param>
    /// <returns>The last verified curve and the number of degrees removed. Zero reductions return this instance.</returns>
    /// <remarks>
    /// Each step reduces the degree by one and removes one copy of each distinct knot from the clamped active net.
    /// Each candidate is checked against the original source. A projection singularity must remain compatible on both sides.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (HomogeneousBSplineCurve Curve, int ReducedDegrees) ReduceDegree(double tolerance, bool asFarAsPossible = false)
    {
        ValidateReductionTolerance(tolerance);
        if (Degree <= 1 || (asFarAsPossible && tolerance == 0))
            return (this, 0);

        var current = this;
        try
        {
            while (current.Degree > 1 && current.RecoverLowerDegree() is { } candidate && FitsDeviation(candidate, tolerance))
            {
                current = candidate;
                if (!asFarAsPossible)
                    break;
            }
        }
        catch (ArithmeticException)
        {
            // A candidate outside the representable range leaves the last verified curve available.
        }
        return (current, Degree - current.Degree);
    }

    private static void ValidateReductionTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private HomogeneousBSplineCurve? RecoverWithoutKnot(double parameter, bool batch, out ScaledNumber squaredResidual)
    {
        squaredResidual = default;
        var span = SplineBasis.FindSpan(_knots, Degree, parameter);
        if (_knots[span] != parameter)
            return null;

        var copies = SplineKnots.CountCopiesEndingAt(_knots, parameter, span);
        var first = span - Degree;
        var last = span - copies;
        var offset = first - 1;
        var length = last + 2 - offset;
        Span<ProjectiveControl> controls = length <= 24 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        Span<ProjectiveControl> scratch = length <= 24 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        for (var i = 0; i < length; i++)
            controls[i] = ProjectiveControl.From(_controls[offset + i]);
        var (left, right, leftFactor, rightFactor) = SplineControlNet.RecoverKnotRemovalSides<ProjectiveControl>(
            _knots, Degree, controls, scratch, first, last, 0, parameter, ProjectiveControl.Recover);
        var fromLeft = scratch[left - offset - 1];
        var fromRight = scratch[right - offset + 1];
        if (right < left)
        {
            if (batch)
                squaredResidual = fromLeft.Subtract(fromRight).SquaredNorm();
            var balance = Math.Max(leftFactor, rightFactor);
            var fraction = .5;
            if (first <= last)
            {
                fraction = batch ? SplineControlNet.BatchRemovalBlend(_knots, Degree, left, parameter)
                    : double.IsFinite(balance) ? (leftFactor / balance) / (leftFactor / balance + rightFactor / balance)
                    : leftFactor == rightFactor ? .5 : double.IsFinite(leftFactor) ? 0 : 1;
            }
            scratch[right - offset + 1] = batch
                ? ProjectiveControl.Blend(fromLeft, fromRight, fraction)
                : ProjectiveControl.Blend(fromRight, fromLeft, fraction);
        }
        else if (batch)
        {
            var reinserted = ProjectiveControl.Blend(fromLeft, fromRight, parameter, _knots[left], _knots[left + Degree + 1]);
            squaredResidual = controls[left - offset].Subtract(reinserted).SquaredNorm();
        }

        var drop = (int)((2L * span - copies - Degree) / 2);
        var points = new HomogeneousPoint3d[_controls.Length - 1];
        _controls.AsSpan(0, drop).CopyTo(points);
        _controls.AsSpan(drop + 1).CopyTo(points.AsSpan(drop));
        if (first > last)
        {
            points[drop] = scratch[first - offset].ToPoint();
        }
        else
        {
            for (int i = first, j = last; j > i; i++, j--)
            {
                if (i != drop)
                    points[i < drop ? i : i - 1] = scratch[i - offset].ToPoint();
                if (j != drop)
                    points[j < drop ? j : j - 1] = scratch[j - offset].ToPoint();
            }
        }

        var knots = new double[_knots.Length - 1];
        _knots.AsSpan(0, span).CopyTo(knots);
        _knots.AsSpan(span + 1).CopyTo(knots.AsSpan(span));
        return new(Degree, points, knots);
    }

    private HomogeneousBSplineCurve? RecoverLowerDegree()
    {
        var source = ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        var ends = source._knots.Distinct().ToArray();
        if ((long)ends.Length * Degree > Array.MaxLength)
            throw new ArithmeticException("The reduced span workspace exceeds the supported array size.");

        // Start with independent reduced Bézier spans, then undo the temporary splits at continuous knots.
        var knots = new double[ends.Length * Degree];
        var controls = new HomogeneousPoint3d[(ends.Length - 1) * Degree];
        var span = new ProjectiveControl[Degree + 1];
        var reduced = new ProjectiveControl[Degree];
        for (var i = 0; i < ends.Length; i++)
        {
            knots.AsSpan(i * Degree, Degree).Fill(ends[i]);
            if (i == ends.Length - 1)
                break;
            source.ReadBezier(ends[i], ends[i + 1], span);
            SplineControlNet.ReduceBezier<ProjectiveControl>(span, reduced);
            for (var j = 0; j < reduced.Length; j++)
                controls[i * Degree + j] = reduced[j].ToPoint();
        }

        var candidate = new HomogeneousBSplineCurve(Degree - 1, controls, knots);
        for (var i = Degree + 1; i < source._controls.Length;)
        {
            var knot = source._knots[i];
            var end = i + 1;
            while (end < source._controls.Length && source._knots[end] == knot)
                end++;
            var keep = end - i - 1;
            for (var multiplicity = Degree; multiplicity > keep; multiplicity--)
            {
                if (candidate.RecoverWithoutKnot(knot, batch: false, out _) is not { } joined)
                    return null;
                candidate = joined;
            }
            i = end;
        }
        return candidate;
    }

    private void ReadBezier(double start, double end, Span<ProjectiveControl> controls) =>
        ReadBezier(_knots, Degree, _controls, default, start, end, controls);

    private static void ReadBezier(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<HomogeneousPoint3d> homogeneous,
        ReadOnlySpan<ProjectiveControl> source, double start, double end, Span<ProjectiveControl> controls)
    {
        var first = SplineBasis.FindSpan(knots, degree, start) - degree;
        Span<ProjectiveControl> original = degree < 24 ? stackalloc ProjectiveControl[degree + 1] : new ProjectiveControl[degree + 1];
        Span<ProjectiveControl> work = degree < 24 ? stackalloc ProjectiveControl[degree + 1] : new ProjectiveControl[degree + 1];
        Span<double> parameters = degree < 64 ? stackalloc double[degree] : new double[degree];
        parameters.Fill(start);
        for (var i = 0; i < original.Length; i++)
            original[i] = source.IsEmpty ? ProjectiveControl.From(homogeneous[first + i]) : source[first + i];

        // The ith Bézier control is the blossom at p-i copies of start and i copies of end.
        for (var i = 0; i < controls.Length; i++)
        {
            if (i > 0)
                parameters[degree - i] = end;
            original.CopyTo(work);
            controls[i] = SplineControlNet.Blossom(knots, first, parameters, work);
        }
    }
}
