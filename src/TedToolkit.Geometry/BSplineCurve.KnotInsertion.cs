// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvRefine in NL_CrvTool.cpp and the SmBSplineCurve insertion entry points in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Returns the same parameterized curve with an interior knot inserted repeatedly.</summary>
    /// <param name="parameter">The finite parameter of the new knot, strictly inside the domain.</param>
    /// <param name="count">The number of copies to insert. Zero returns this curve.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is negative or exceeds the degree, or a nonzero insertion targets a parameter outside the open domain.</exception>
    /// <exception cref="ArgumentException">The resulting multiplicity exceeds the degree.</exception>
    public BSplineCurve InsertKnot(double parameter, int count = 1)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0)
            return this;
        if (count > Degree)
            throw new ArgumentOutOfRangeException(nameof(count), "The count cannot exceed the degree.");
        if (!(DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the curve domain.");

        Span<double> insertions = count <= 64 ? stackalloc double[count] : new double[count];
        insertions.Fill(parameter);
        return InsertSortedKnots(insertions, nameof(parameter));
    }

    /// <summary>Refines the curve by inserting the supplied interior knots while preserving its parameterized shape.</summary>
    /// <param name="knotsToInsert">Interior parameters in any order. Each appearance contributes one to the multiplicity.</param>
    /// <returns>The refined curve, or this instance for an empty sequence.</returns>
    /// <exception cref="ArgumentException">A knot is outside the open domain or would exceed the degree in multiplicity.</exception>
    public BSplineCurve InsertKnots(ReadOnlySpan<double> knotsToInsert)
    {
        if (knotsToInsert.IsEmpty)
            return this;

        var sorted = knotsToInsert.ToArray();
        foreach (var parameter in sorted)
        {
            if (!(DomainStart < parameter && parameter < DomainEnd))
                throw new ArgumentException("Every new knot must be strictly inside the curve domain.", nameof(knotsToInsert));
        }
        Array.Sort(sorted);
        return InsertSortedKnots(sorted, nameof(knotsToInsert));
    }

    /// <summary>Distributes and inserts a number of new knots in the supplied interval or the full curve domain.</summary>
    /// <param name="count">The number of distinct new knots to insert. Zero returns this curve.</param>
    /// <param name="interval">The subinterval to refine, or null for the full curve domain.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is negative or the resulting knot vector would be too large.</exception>
    /// <exception cref="ArgumentException">The interval is invalid or has too few distinct representable positions.</exception>
    public BSplineCurve InsertKnots(int count, ParameterInterval? interval = null)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, Array.MaxLength - _knots.Length);
        if (count == 0)
            return this;
        var activeKnots = _knots.AsSpan(Degree, _controlPoints.Length - Degree + 1);
        if (!SplineKnots.TryDistributeInsertions(activeKnots, interval ?? new(DomainStart, DomainEnd), count, out var insertions))
            throw new ArgumentException("The interval cannot accommodate the requested knot count.", nameof(interval));
        return InsertSortedKnots(insertions, nameof(count));
    }

    /// <summary>Refines each active span according to an estimated geometric distance.</summary>
    /// <param name="distance">The finite positive target spacing in model units.</param>
    /// <returns>The same parameterized curve with new knots, or this instance if no knots are inserted.</returns>
    /// <remarks>
    /// A ten-chord estimate controls the number of insertions per span. The new knots are evenly
    /// spaced in parameter space. A nonuniform parameterization can exceed the target spacing.
    /// Spans narrower than 1e-6 in parameter units are skipped.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance is invalid or would produce too many knots.</exception>
    /// <exception cref="ArithmeticException">The estimated length or required parameter positions cannot be represented.</exception>
    public BSplineCurve InsertKnotsByDistance(double distance)
    {
        Func<double, SplineKnotSide, Point3d> evaluate = Evaluate;
        var insertions = SplineKnots.PlanDistanceInsertions(_knots, Degree, distance,
            (start, end) => SplineArcLength.EstimateSpanChordLength(start, end, evaluate));
        return insertions.Length == 0 ? this : InsertSortedKnots(insertions, nameof(distance));
    }

    private BSplineCurve InsertSortedKnots(ReadOnlySpan<double> insertions, string argumentName, bool allowFullMultiplicity = false)
    {
        SplineKnots.ValidateCurveInsertions(_knots, Degree, insertions, allowFullMultiplicity ? Degree + 1 : Degree, argumentName);
        var points = new Point3d[_controlPoints.Length + insertions.Length];
        var weights = _weights.Length == 0 ? [] : new double[points.Length];
        var knots = SplineKnots.RefineCurve(_knots, Degree, insertions,
            new CartesianRefinementControls(_controlPoints, _weights, points, weights));
        return FromControlNet(Degree, points, knots, weights);
    }

    private readonly struct CartesianRefinementControls(Point3d[] sourcePoints, double[] sourceWeights,
        Point3d[] points, double[] weights) : SplineKnots.IRefinementControls
    {
        public void CopyFromSource(int source, int target, int count)
        {
            sourcePoints.AsSpan(source, count).CopyTo(points.AsSpan(target));
            if (weights.Length != 0)
                sourceWeights.AsSpan(source, count).CopyTo(weights.AsSpan(target));
        }

        public void CopyWithinTarget(int source, int target)
        {
            points[target] = points[source];
            if (weights.Length != 0)
                weights[target] = weights[source];
        }

        public void Blend(int index, double leftDistance, double rightDistance, double width)
        {
            var rational = weights.Length != 0;
            var (point, weight) = SplineControlNet.BlendCartesian(points[index], points[index + 1],
                rational ? weights[index] : 1, rational ? weights[index + 1] : 1, leftDistance, rightDistance, width);
            points[index] = point;
            if (rational)
                weights[index] = weight;
        }
    }
}
