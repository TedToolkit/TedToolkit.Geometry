// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_FitCrvKnotsAndTangents and the endpoint interpolation knot rules, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies how a vector constrains an endpoint of an interpolating curve.</summary>
public enum SplineEndpointConstraintKind
{
    /// <summary>Uses the vector as the derivative in the interpolation parameter units.</summary>
    Derivative,

    /// <summary>Uses the direction and derives the speed from the samples and parameter interval.</summary>
    TangentDirection,
}

/// <summary>A first-derivative or tangent-direction constraint at one end of an open interpolating spline.</summary>
/// <param name="Vector">The finite vector, oriented toward increasing parameter. A direction must be nonzero.</param>
/// <param name="Kind">The interpretation of the vector.</param>
public readonly record struct SplineEndpointConstraint(Vector3d Vector,
    SplineEndpointConstraintKind Kind = SplineEndpointConstraintKind.Derivative);

/// <summary>The interpolant and the suggested knot vector augmented with knots needed by the fit.</summary>
public sealed class SplineEndpointInterpolationResult
{
    private readonly double[] _updatedKnots;

    internal SplineEndpointInterpolationResult(BSplineCurve curve, double[] updatedKnots)
    {
        Curve = curve;
        _updatedKnots = updatedKnots;
    }

    /// <summary>The interpolating curve on the selected knot vector.</summary>
    public BSplineCurve Curve { get; }

    /// <summary>
    /// The input suggestion with a copy of each required fallback knot inserted.
    /// With an empty suggestion, this is the knot vector of the curve.
    /// </summary>
    public ReadOnlySpan<double> UpdatedKnots => _updatedKnots;
}

public sealed partial class BSplineCurve
{
    /// <summary>Interpolates samples and optional endpoint constraints while selecting knots from a suggested basis.</summary>
    /// <param name="points">At least two finite sample positions in interpolation order.</param>
    /// <param name="start">The optional constraint at the lower parameter bound.</param>
    /// <param name="end">The optional constraint at the upper parameter bound.</param>
    /// <param name="degree">The spline degree, at least two and below the sum of the sample and constraint counts.</param>
    /// <param name="parameters">
    /// One strictly increasing finite parameter per sample, with finite total width. Empty uses chord-length
    /// parameters on the suggested domain or on [0, 1].
    /// </param>
    /// <param name="suggestedKnots">
    /// An optional clamped expanded knot vector. Its degree is inferred from its endpoint multiplicity.
    /// When parameters are provided, the suggestion must have the same bounds.
    /// </param>
    /// <param name="knotSelectionFraction">
    /// A value in [0, 1] controlling the width of the search intervals around the averaged knots.
    /// Zero selects the averaged knots. One uses the full open search intervals.
    /// </param>
    /// <returns>The curve on its selected knots and the separately augmented suggestion.</returns>
    /// <remarks>
    /// The derivative magnitude for a tangent direction is the polygon length multiplied by the parameter range width.
    /// </remarks>
    /// <exception cref="ArgumentException">The samples, endpoint constraints, parameters, or knots are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree or selection fraction is invalid.</exception>
    /// <exception cref="ArithmeticException">The fit cannot be represented with finite controls and distinct selected knots.</exception>
    public static SplineEndpointInterpolationResult InterpolateWithEndpointConstraints(ReadOnlySpan<Point3d> points,
        SplineEndpointConstraint? start = null, SplineEndpointConstraint? end = null, int degree = 3,
        ReadOnlySpan<double> parameters = default, ReadOnlySpan<double> suggestedKnots = default, double knotSelectionFraction = 1)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 2);
        if (!(knotSelectionFraction >= 0 && knotSelectionFraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(knotSelectionFraction));

        Span<Vector3d> startDerivatives = stackalloc Vector3d[start.HasValue ? 1 : 0];
        Span<Vector3d> endDerivatives = stackalloc Vector3d[end.HasValue ? 1 : 0];
        if (start is { } startConstraint)
            startDerivatives[0] = startConstraint.Vector;
        if (end is { } endConstraint)
            endDerivatives[0] = endConstraint.Vector;
        ValidateInterpolation(points, degree, startDerivatives, endDerivatives);
        var suggestedDegree = suggestedKnots.IsEmpty ? 0 : ValidateSuggestedKnots(suggestedKnots);

        if (parameters.IsEmpty)
            parameters = GenerateEndpointParameters(points, suggestedKnots);
        else
        {
            ValidateInterpolationParameters(parameters, points.Length);
            if (!suggestedKnots.IsEmpty && (parameters[0] != suggestedKnots[0] || parameters[^1] != suggestedKnots[^1]))
                throw new ArgumentException("Sample parameters must span the suggested knot vector.", nameof(parameters));
        }

        var magnitude = 0.0;
        if (start?.Kind == SplineEndpointConstraintKind.TangentDirection || end?.Kind == SplineEndpointConstraintKind.TangentDirection)
        {
            magnitude = GetSamplePolygonLength(points) * (parameters[^1] - parameters[0]);
            if (!double.IsFinite(magnitude))
                throw new ArithmeticException("The endpoint tangent scale exceeds the finite coordinate range.");
        }
        if (start is { } startValue)
            startDerivatives[0] = EndpointDerivative(startValue, magnitude, nameof(start));
        if (end is { } endValue)
            endDerivatives[0] = EndpointDerivative(endValue, magnitude, nameof(end));

        var selected = AverageInterpolationKnots(parameters, degree, startDerivatives.Length, endDerivatives.Length);
        var updated = selected;
        if (!suggestedKnots.IsEmpty)
        {
            var bounds = EndpointSelectionBounds(parameters, degree - 1, startDerivatives.Length, endDerivatives.Length);
            var interiorStart = suggestedDegree + 1;
            updated = SelectEndpointKnots(selected, degree, bounds, suggestedKnots, interiorStart, knotSelectionFraction);
        }
        var curve = SolveInterpolatingCurve(points, parameters, selected, degree, startDerivatives, endDerivatives, degree);
        return new(curve, updated);
    }

    private static double[] GenerateEndpointParameters(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> suggested)
    {
        var parameters = GetInterpolationParameters(points, SplineInterpolationParameterization.ChordLength, minimumChordLength: 0);
        if (suggested.IsEmpty || (suggested[0] == 0 && suggested[^1] == 1))
            return parameters;
        for (var i = 1; i < parameters.Length - 1; i++)
        {
            var mapped = BlendParameter(suggested[0], suggested[^1], parameters[i]);
            var previous = i == 1 ? suggested[0] : parameters[i - 1];
            if (!(previous < mapped && mapped < suggested[^1]))
                throw new ArithmeticException("The suggested parameter interval cannot separate the sample sites.");
            parameters[i] = mapped;
        }
        parameters[0] = suggested[0];
        parameters[^1] = suggested[^1];
        return parameters;
    }

    private static int ValidateSuggestedKnots(ReadOnlySpan<double> knots)
    {
        var degree = 0;
        while (degree + 1 < knots.Length && knots[degree + 1] == knots[0])
            degree++;
        var controls = knots.Length - degree - 1;
        if (degree == 0 || controls <= degree)
            throw new ArgumentException("The suggestion must be a clamped knot vector of positive degree.", "suggestedKnots");
        SplineBasis.ValidateKnots(knots, degree, controls, "suggestedKnots");
        return degree;
    }

    private static Vector3d EndpointDerivative(SplineEndpointConstraint constraint, double magnitude, string argument)
    {
        if (constraint.Kind == SplineEndpointConstraintKind.Derivative)
            return constraint.Vector;
        if (constraint.Kind != SplineEndpointConstraintKind.TangentDirection)
            throw new ArgumentOutOfRangeException(argument, "The endpoint constraint kind is unsupported.");
        if (!constraint.Vector.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A tangent direction must be nonzero.", argument);
        return unit.Scale(magnitude);
    }

    private static double[] EndpointSelectionBounds(ReadOnlySpan<double> parameters, int degree, int startCount, int endCount)
    {
        if (degree > 1 || startCount + endCount == 0)
            return AverageInterpolationKnots(parameters, degree, startCount, endCount);

        // A quadratic fit uses the native degree-one auxiliary basis for its search bounds.
        var count = parameters.Length + startCount + endCount;
        var bounds = new double[count + 2];
        bounds.AsSpan(0, 2).Fill(parameters[0]);
        bounds.AsSpan(count).Fill(parameters[^1]);
        var twoPointsWithBothEnds = parameters.Length == 2 && startCount + endCount == 2;
        if (startCount == 1)
            bounds[2] = BlendParameter(parameters[0], parameters[1], twoPointsWithBothEnds ? 0.25 : 0.5);
        parameters[1..^1].CopyTo(bounds.AsSpan(2 + startCount));
        if (endCount == 1)
            bounds[count - 1] = BlendParameter(parameters[^2], parameters[^1], twoPointsWithBothEnds ? 0.75 : 0.5);
        return bounds;
    }

    private static double[] SelectEndpointKnots(double[] selected, int degree, ReadOnlySpan<double> bounds,
        ReadOnlySpan<double> suggested, int interiorStart, double fraction)
    {
        var controlCount = selected.Length - degree - 1;
        var additions = new double[controlCount - degree - 1];
        var added = 0;
        var candidate = interiorStart;
        var candidateEnd = suggested.Length - interiorStart;
        for (var i = degree + 1; i < controlCount; i++)
        {
            var ideal = selected[i];
            var lower = fraction == 1 ? bounds[i - 1] : BlendParameter(ideal, bounds[i - 1], fraction);
            var upper = fraction == 1 ? bounds[i] : BlendParameter(ideal, bounds[i], fraction);
            while (candidate < candidateEnd && suggested[candidate] <= lower)
                candidate++;

            var best = -1;
            var bestDistance = upper - lower;
            while (candidate < candidateEnd && suggested[candidate] < upper)
            {
                var distance = Math.Abs(ideal - suggested[candidate]);
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    best = candidate;
                }
                candidate++;
            }
            if (best >= 0)
                selected[i] = suggested[best];
            else
                additions[added++] = ideal;

            if (!(selected[i - 1] < selected[i] && selected[i] < selected[controlCount]))
                throw new ArithmeticException("The selected knots cannot be separated in double precision.");
        }
        return MergeEndpointKnots(suggested, additions.AsSpan(0, added));
    }

    private static double[] MergeEndpointKnots(ReadOnlySpan<double> suggested, ReadOnlySpan<double> additions)
    {
        if (additions.Length > Array.MaxLength - suggested.Length)
            throw new ArgumentException("The augmented suggestion would exceed the supported array size.", "suggestedKnots");
        var output = new double[suggested.Length + additions.Length];
        var original = 0;
        var added = 0;
        while (original < suggested.Length && added < additions.Length)
        {
            var index = original + added;
            output[index] = suggested[original] < additions[added] ? suggested[original++] : additions[added++];
        }
        suggested[original..].CopyTo(output.AsSpan(original + added));
        additions[added..].CopyTo(output.AsSpan(original + added));
        return output;
    }
}
