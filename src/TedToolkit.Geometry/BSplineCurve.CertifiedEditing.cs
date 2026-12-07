using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Attempts to remove one interior knot and certify the entire deviation against this curve.</summary>
    /// <param name="parameter">An interior knot of this clamped polynomial curve.</param>
    /// <param name="tolerance">The finite nonnegative model-space deviation limit.</param>
    /// <param name="curve">The edited curve on success.</param>
    /// <param name="bound">The deviation bound when a candidate was found, including when it exceeds the tolerance.</param>
    /// <returns>Whether the candidate satisfies the limit.</returns>
    /// <exception cref="ArgumentException">The curve, parameter, or tolerance is invalid.</exception>
    public bool TryRemoveKnotCertified(double parameter, double tolerance, [NotNullWhen(true)] out BSplineCurve? curve, out double? bound)
    {
        RequirePolynomialDeviationCurve();
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(DomainStart < parameter && parameter < DomainEnd) || !Knots.Contains(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter), "An existing interior knot is required.");

        var (candidate, count) = RemoveKnot(parameter, double.MaxValue);
        curve = null;
        bound = count == 0 ? null : GetCertifiedDeviationBound(candidate);
        if (!(bound <= tolerance))
            return false;
        curve = candidate;
        return true;
    }

    /// <summary>Attempts to lower the degree and certify the entire deviation against this curve.</summary>
    /// <param name="degree">The target degree, between one and this curve's degree.</param>
    /// <param name="tolerance">The finite nonnegative model-space deviation limit.</param>
    /// <param name="curve">The edited curve on success.</param>
    /// <param name="bound">The deviation bound when a candidate was found, including when it exceeds the tolerance.</param>
    /// <returns>Whether the candidate satisfies the limit.</returns>
    /// <exception cref="ArgumentException">The curve, degree, or tolerance is invalid.</exception>
    public bool TryReduceDegreeCertified(int degree, double tolerance, [NotNullWhen(true)] out BSplineCurve? curve, out double? bound)
    {
        RequirePolynomialDeviationCurve();
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, Degree);
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (degree == Degree)
        {
            curve = this;
            bound = 0;
            return true;
        }

        BSplineCurve? candidate = this;
        while (candidate is not null && candidate.Degree > degree)
            candidate = candidate.CreateDegreeReductionCandidate();
        curve = null;
        bound = candidate is null ? null : GetCertifiedDeviationBound(candidate);
        if (candidate is null || !(bound <= tolerance))
            return false;
        curve = candidate;
        return true;
    }
}
