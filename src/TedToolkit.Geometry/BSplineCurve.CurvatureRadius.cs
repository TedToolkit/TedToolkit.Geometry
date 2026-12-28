// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts MinimizeRadiusOfCurvature in curve/curve/p4.rs and the radius check in nurbs/b_spline_curve/p3.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Represents the smallest measured curvature radius and its parameter.</summary>
/// <param name="Parameter">The original spline parameter.</param>
/// <param name="Radius">The radius in model units.</param>
/// <param name="Side">The in-span evaluation side at a knot.</param>
/// <param name="IsLimit">Whether the radius is the zero limit at a stationary parameter.</param>
public readonly record struct BSplineCurvatureRadiusMinimum(double Parameter, double Radius, SplineKnotSide Side, bool IsLimit = false);

/// <summary>Represents a curvature radius below the curve's regularity threshold.</summary>
/// <param name="Minimum">The minimum radius and its witness.</param>
/// <param name="Tolerance">The radius threshold in model units.</param>
public readonly record struct BSplineSmallRadiusIssue(BSplineCurvatureRadiusMinimum Minimum, double Tolerance);

public sealed partial class BSplineCurve
{
    /// <summary>Finds the minimum finite radius of curvature in the specified interval.</summary>
    /// <param name="interval">The closed search interval, or the natural domain when omitted.</param>
    /// <param name="cancellationToken">Cancels the span and candidate scans.</param>
    /// <returns>A parameter and radius, or null when the search finds no finite radius.</returns>
    /// <remarks>Both sides of a shared knot are eligible. Straight spans have infinite radius. A stationary
    /// endpoint can supply a zero limiting radius when the one-sided curvature diverges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval lies outside the spline domain or has no width.</exception>
    /// <exception cref="ArithmeticException">The span polynomial cannot be evaluated at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BSplineCurvatureRadiusMinimum? FindMinimumCurvatureRadius(ParameterInterval? interval = null,
        CancellationToken cancellationToken = default) =>
        SearchMinimumCurvatureRadius(interval ?? new ParameterInterval(DomainStart, DomainEnd), null, cancellationToken);

    /// <summary>Checks the smallest curvature radius against the curve's regularity threshold.</summary>
    /// <param name="cancellationToken">Cancels the control and curvature scans.</param>
    /// <returns>The minimum when its radius is below the threshold, or null.</returns>
    /// <remarks>The threshold uses the control-box diagonal divided by the domain width and by ten thousand.
    /// Point-sized curves skip the radius check. A stationary endpoint's limiting radius is available
    /// through <see cref="FindMinimumCurvatureRadius"/>. This check uses radii at regular parameters.</remarks>
    /// <exception cref="ArithmeticException">The span polynomial or threshold cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BSplineSmallRadiusIssue? FindSmallCurvatureRadius(CancellationToken cancellationToken = default) =>
        FindSmallCurvatureRadius(null, cancellationToken);

    internal BSplineSmallRadiusIssue? FindSmallCurvatureRadius(
        Func<SplineKnotSide, double, double?>? measureExemptStretch, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (IsPointSizedForSplineValidation(ReadSplineValidationControlBounds(cancellationToken)))
            return null;
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var limit = ReadSplineRegularityThreshold(domain);
        var start = measureExemptStretch?.Invoke(SplineKnotSide.Right, limit);
        var end = measureExemptStretch?.Invoke(SplineKnotSide.Left, limit);
        var bound = ReadBezierRegularityBounds(cancellationToken);
        if (bound is { } bezier ? BezierBoundClears(bezier.Radius, limit) :
            ReadEnclosedRegularityBounds(domain, 0, limit, cancellationToken) is { } enclosed && EnclosureClears(enclosed.Radius, limit))
            return null;
        var minimum = SearchMinimumCurvatureRadius(domain, KeepCandidate, cancellationToken);
        return minimum is { } found && found.Radius < limit ? new(found, limit) : null;

        bool KeepCandidate(BSplineCurvatureRadiusMinimum item) => !item.IsLimit && (item.Radius >= limit ||
            (!start.HasValue || item.Parameter - domain.Min > start.Value) &&
            (!end.HasValue || domain.Max - item.Parameter > end.Value));
    }

    private BSplineCurvatureRadiusMinimum? SearchMinimumCurvatureRadius(ParameterInterval domain,
        Func<BSplineCurvatureRadiusMinimum, bool>? accept, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (domain.Min < DomainStart || domain.Max > DomainEnd || !(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var source = RefinePointQuerySpans(domain);
        BSplineCurvatureRadiusMinimum? minimum = null;
        for (var i = Degree; i < source._controlPoints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var min = source._knots[i];
            var max = source._knots[i + 1];
            if (min == max)
                continue;
            var first = i - Degree;
            var points = source._controlPoints.AsSpan(first, Degree + 1);
            ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] : source._weights.AsSpan(first, Degree + 1);
            if (ReadCurvaturePolynomials(points, weights) is not { } data)
                continue;

            Consider(min, 0, SplineKnotSide.Right, data.SpeedSquare, data.BendSquare);
            var magnitude = MaximumControlMagnitude(data.Slope);
            if (!double.IsFinite(magnitude))
                throw new ArithmeticException("The curvature polynomial exceeds the finite range.");
            if (data.Slope.Any(c => c < 0) && data.Slope.Any(c => c > 0))
            {
                for (var c = 0; c < data.Slope.Length; c++)
                    data.Slope[c] /= magnitude;
                foreach (var t in ReadCurvatureRoots(data.Slope))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var parameter = double.Lerp(min, max, t);
                    if (parameter > min && parameter < max)
                        Consider(parameter, t, SplineKnotSide.Right, data.SpeedSquare, data.BendSquare);
                }
            }
            Consider(max, 1, SplineKnotSide.Left, data.SpeedSquare, data.BendSquare);
        }
        return minimum;

        void Consider(double t, double local, SplineKnotSide side, double[] speedSquare, double[] bendSquare)
        {
            Span<Vector3d> jet = stackalloc Vector3d[2];
            EvaluateDerivatives(t, jet, side);
            var limit = jet[0] == default && HasZeroRadiusLimit(speedSquare, bendSquare, local);
            var radius = limit ? 0 : RadiusFromDerivatives(jet[0], jet[1]);
            if (!double.IsFinite(radius) || minimum is { } current && radius >= current.Radius)
                return;
            var candidate = new BSplineCurvatureRadiusMinimum(t, radius, side, limit);
            if (accept is null || accept(candidate))
                minimum = candidate;
        }
    }

    // Topology checks revisit the same high-degree spans, including after a record round trip.
    // Only the normalized polynomial is shared. Domain mapping, endpoint exemptions and
    // one-sided derivatives belong to the current query. A collision simply replaces one slot.
    private sealed record CurvatureRoots(double[] Slope, double[] Roots);
    private static readonly CurvatureRoots?[] CurvatureRootCache = new CurvatureRoots?[256];

    private static ReadOnlySpan<double> ReadCurvatureRoots(double[] slope)
    {
        if (slope.Length is < 32 or > 128)
            return IsolateBernsteinRoots(slope, 16 * PointQueryRoundoff, exactBoundaryZeros: true).ToArray();

        var bits = MemoryMarshal.AsBytes(slope.AsSpan());
        var hash = new HashCode();
        hash.AddBytes(bits);
        ref var slot = ref CurvatureRootCache[hash.ToHashCode() & (CurvatureRootCache.Length - 1)];
        var cached = Volatile.Read(ref slot);
        if (cached is not null && bits.SequenceEqual(MemoryMarshal.AsBytes(cached.Slope.AsSpan())))
            return cached.Roots;

        var roots = IsolateBernsteinRoots(slope, 16 * PointQueryRoundoff, exactBoundaryZeros: true).ToArray();
        Volatile.Write(ref slot, new CurvatureRoots(slope, roots));
        return roots;
    }

    private static (double[] Slope, double[] SpeedSquare, double[] BendSquare)? ReadCurvaturePolynomials(
        ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
    {
        var (q, w) = ReadVelocityNumerator(points, weights);
        if (q.Length <= 1)
            return null;
        var x = Array.ConvertAll(q, v => v.X);
        var y = Array.ConvertAll(q, v => v.Y);
        var z = Array.ConvertAll(q, v => v.Z);
        var dx = DifferentiateBernstein(x);
        var dy = DifferentiateBernstein(y);
        var dz = DifferentiateBernstein(z);
        var u = DifferenceOfProducts(y, dz, z, dy);
        var v = DifferenceOfProducts(z, dx, x, dz);
        var h = DifferenceOfProducts(x, dy, y, dx);
        var scale = Math.Max(MaximumControlMagnitude(u), Math.Max(MaximumControlMagnitude(v), MaximumControlMagnitude(h)));
        if (scale == 0)
            return null;
        for (var i = 0; i < u.Length; i++)
            (u[i], v[i], h[i]) = (u[i] / scale, v[i] / scale, h[i] / scale);

        // Squared curvature is proportional to N W⁴ / S³, with N = |Q × Q'|² and S = |Q|².
        var n = SquareNorm(u, v, h);
        var s = SquareNorm(x, y, z);
        var slope = BernsteinPolynomial.Multiply(s, DifferentiateBernstein(n));
        var denominatorSlope = BernsteinPolynomial.Multiply(n, DifferentiateBernstein(s));
        for (var i = 0; i < slope.Length; i++)
            slope[i] -= 3 * denominatorSlope[i];
        if (w.Length == 0)
            return (slope, s, n);
        var weighted = BernsteinPolynomial.Multiply(slope, w);
        var weightSlope = BernsteinPolynomial.Multiply(BernsteinPolynomial.Multiply(s, n), DifferentiateBernstein(w));
        for (var i = 0; i < weighted.Length; i++)
            weighted[i] += 4 * weightSlope[i];
        return (weighted, s, n);

        static double[] DifferenceOfProducts(double[] a, double[] b, double[] c, double[] d)
        {
            var first = BernsteinPolynomial.Multiply(a, b);
            var second = BernsteinPolynomial.Multiply(c, d);
            for (var i = 0; i < first.Length; i++)
                first[i] -= second[i];
            return first;
        }
    }

    private static bool HasZeroRadiusLimit(double[] speedSquare, double[] bendSquare, double parameter)
    {
        var speedOrder = FirstNonzeroOrder(speedSquare, parameter);
        var bendOrder = FirstNonzeroOrder(bendSquare, parameter);
        return speedOrder > 0 && speedOrder != int.MaxValue && bendOrder != int.MaxValue && 3 * speedOrder > bendOrder;

        static int FirstNonzeroOrder(double[] polynomial, double t)
        {
            var work = new double[polynomial.Length];
            for (var order = 0; polynomial.Length > 0; order++)
            {
                var scale = MaximumControlMagnitude(polynomial);
                if (scale == 0)
                    break;
                if (Math.Abs(EvaluateBernstein(polynomial, t, work)) > 32 * PointQueryRoundoff * scale)
                    return order;
                polynomial = DifferentiateBernstein(polynomial);
            }
            return int.MaxValue;
        }
    }

    internal static double RadiusFromDerivatives(Vector3d velocity, Vector3d acceleration)
    {
        var scale = velocity.MaximumMagnitude;
        var bendScale = acceleration.MaximumMagnitude;
        if (scale == 0 || bendScale == 0)
            return double.PositiveInfinity;
        var scaledVelocity = velocity.Divide(scale);
        var length = scaledVelocity.Length;
        var bend = scaledVelocity.Divide(length).Cross(acceleration.Divide(bendScale)).Length;
        if (bend == 0)
            return double.PositiveInfinity;
        var speed = ScaledNumber.From(scale).Multiply(ScaledNumber.From(length));
        return speed.Multiply(speed).Divide(ScaledNumber.From(bend).Multiply(ScaledNumber.From(bendScale))).ToDouble();
    }
}
