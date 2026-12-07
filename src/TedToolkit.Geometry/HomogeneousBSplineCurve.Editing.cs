// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous control operations in N_CrvInsertKnot, N_CrvRefine, N_CrvSplit, and N_CrvReverse.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Inserts copies of one interior knot while preserving the parameterized homogeneous curve.</summary>
    /// <param name="parameter">The finite knot parameter strictly inside the active domain.</param>
    /// <param name="count">The number of copies to insert. Zero returns this curve.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count or the parameter for a nonzero insertion is invalid.</exception>
    /// <exception cref="ArgumentException">The resulting multiplicity would exceed the degree.</exception>
    public HomogeneousBSplineCurve InsertKnot(double parameter, int count = 1)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0)
            return this;
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, Degree);
        if (!(DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the curve domain.");

        Span<double> insertions = count <= 64 ? stackalloc double[count] : new double[count];
        insertions.Fill(parameter);
        return Refine(insertions, Degree, nameof(parameter));
    }

    /// <summary>Refines the homogeneous curve at the supplied interior parameters.</summary>
    /// <param name="knotsToInsert">Interior parameters in any order, with a resulting multiplicity of at most degree plus one.</param>
    /// <returns>The refined curve, or this instance for an empty sequence.</returns>
    /// <exception cref="ArgumentException">A parameter is outside the open domain or the resulting net is invalid.</exception>
    public HomogeneousBSplineCurve InsertKnots(ReadOnlySpan<double> knotsToInsert)
    {
        if (knotsToInsert.IsEmpty)
            return this;
        var sorted = knotsToInsert.ToArray();
        foreach (var parameter in sorted)
            if (!(DomainStart < parameter && parameter < DomainEnd))
                throw new ArgumentException("Every new knot must be strictly inside the curve domain.", nameof(knotsToInsert));

        Array.Sort(sorted);
        return Refine(sorted, Degree + 1, nameof(knotsToInsert));
    }

    /// <summary>Distributes and inserts distinct knots over all or part of the active domain.</summary>
    /// <param name="count">The number of new knots to insert. Zero returns this curve.</param>
    /// <param name="interval">The subinterval to refine, or null for the full active domain.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is negative or would make the net too large.</exception>
    /// <exception cref="ArgumentException">The interval cannot accommodate the requested insertions.</exception>
    public HomogeneousBSplineCurve InsertKnots(int count, ParameterInterval? interval = null)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, Array.MaxLength - _knots.Length);
        if (count == 0)
            return this;
        var active = _knots.AsSpan(Degree, _controls.Length - Degree + 1);
        if (!SplineKnots.TryDistributeInsertions(active, interval ?? new(DomainStart, DomainEnd), count, out var insertions))
            throw new ArgumentException("The interval cannot accommodate the requested knot count.", nameof(interval));
        return Refine(insertions, Degree + 1, nameof(interval));
    }

    /// <summary>Refines each active span according to an estimated geometric distance.</summary>
    /// <param name="distance">The finite positive target spacing in model units.</param>
    /// <returns>The same parameterized homogeneous curve with new knots, or this instance if none are inserted.</returns>
    /// <remarks>
    /// A ten-chord estimate controls the number of insertions per span. The new knots are evenly spaced
    /// in parameter space. A nonuniform parameterization can exceed the target spacing. Spans narrower
    /// than 1e-6 in parameter units are skipped. Each sampled span must have a defined projection.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance is invalid or would produce too many knots.</exception>
    /// <exception cref="ArithmeticException">A span contains a projection singularity or its estimate or parameter positions cannot be represented.</exception>
    public HomogeneousBSplineCurve InsertKnotsByDistance(double distance)
    {
        var insertions = SplineKnots.PlanDistanceInsertions(_knots, Degree, distance, EstimateDistanceRefinementSpan);
        return insertions.Length == 0 ? this : Refine(insertions, Degree + 1, nameof(distance));
    }

    private double EstimateDistanceRefinementSpan(double start, double end)
    {
        var controls = new ProjectiveControl[Degree + 1];
        ReadBezier(start, end, controls);
        VisitProjectedBezierPieces(controls);
        return SplineArcLength.EstimateSpanChordLength(start, end, Evaluate);
    }

    /// <summary>Splits the homogeneous curve into two pieces at an interior parameter.</summary>
    /// <param name="parameter">The finite parameter strictly inside the active domain.</param>
    /// <param name="snapTolerance">
    /// A finite nonnegative tolerance in parameter units. If positive, the first active knot strictly within this
    /// tolerance replaces the supplied parameter. Zero uses the exact parameter.
    /// </param>
    /// <returns>The lower- and higher-parameter pieces with clamped endpoints at the split.</returns>
    /// <remarks>At full multiplicity the pieces retain their independent one-sided homogeneous controls.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid or the supplied or snapped parameter is outside the open domain.</exception>
    public (HomogeneousBSplineCurve Left, HomogeneousBSplineCurve Right) Split(double parameter, double snapTolerance = 0)
    {
        var (split, insertions, leftCount, rightStart, leftKnots, rightKnots) =
            SplineKnots.PrepareCurveSplit(_knots, Degree, parameter, snapTolerance);
        var refined = InsertKnot(split, insertions);
        return (new(Degree, refined.ControlPoints[..leftCount], leftKnots),
            new(Degree, refined.ControlPoints[rightStart..], rightKnots));
    }

    /// <summary>Reverses the controls and reflects the full knot vector about the midpoint of its outermost knots.</summary>
    /// <exception cref="ArithmeticException">The reflection would merge distinct knots after rounding.</exception>
    public HomogeneousBSplineCurve Reverse()
    {
        var knots = SplineKnots.ReverseKnots(_knots);
        var controls = (HomogeneousPoint3d[])_controls.Clone();
        Array.Reverse(controls);
        return new(Degree, controls, knots);
    }

    /// <summary>Reverses the curve and reflects an interval by the same parameter mapping.</summary>
    /// <param name="interval">An interval with finite, ordered endpoints.</param>
    /// <returns>The reversed curve and the reflected interval in increasing parameter order.</returns>
    /// <exception cref="ArgumentException">The interval endpoints are invalid.</exception>
    /// <exception cref="ArithmeticException">The reflection cannot preserve distinct knots or finite interval endpoints.</exception>
    public (HomogeneousBSplineCurve Curve, ParameterInterval Interval) Reverse(ParameterInterval interval)
    {
        var mapped = SplineKnots.ReverseCurveInterval(_knots, interval);
        return (Reverse(), mapped);
    }

    internal HomogeneousBSplineCurve Refine(ReadOnlySpan<double> insertions, int maximumMultiplicity, string argumentName)
    {
        SplineKnots.ValidateCurveInsertions(_knots, Degree, insertions, maximumMultiplicity, argumentName);
        var controls = new HomogeneousPoint3d[_controls.Length + insertions.Length];
        var knots = SplineKnots.RefineCurve(_knots, Degree, insertions, new HomogeneousRefinementControls(_controls, controls));
        return new(Degree, controls, knots);
    }

    internal readonly struct HomogeneousRefinementControls(HomogeneousPoint3d[] sourceControls, HomogeneousPoint3d[] controls)
        : SplineKnots.IRefinementControls
    {
        public void CopyFromSource(int source, int target, int count) =>
            sourceControls.AsSpan(source, count).CopyTo(controls.AsSpan(target));

        public void CopyWithinTarget(int source, int target) => controls[target] = controls[source];

        public void Blend(int index, double leftDistance, double rightDistance, double width)
        {
            if (leftDistance == 0)
            {
                controls[index] = controls[index + 1];
                return;
            }
            if (rightDistance == 0)
                return;

            var left = controls[index];
            var right = controls[index + 1];
            var a = ScaledNumber.From(leftDistance);
            var b = ScaledNumber.From(rightDistance);
            var span = ScaledNumber.From(width);
            controls[index] = new(new(
                BlendComponent(left.Numerator.X, right.Numerator.X),
                BlendComponent(left.Numerator.Y, right.Numerator.Y),
                BlendComponent(left.Numerator.Z, right.Numerator.Z)),
                BlendComponent(left.Weight, right.Weight));

            double BlendComponent(double first, double second)
            {
                if (first == second)
                    return first;
                var blended = ScaledNumber.From(first).Multiply(a).Add(ScaledNumber.From(second).Multiply(b)).Divide(span);
                return Math.Clamp(blended.ToDouble(), Math.Min(first, second), Math.Max(first, second));
            }
        }
    }
}
