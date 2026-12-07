// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ParallelToVector in curve/curve/{p3,p4,p7}.rs.

namespace TedToolkit.Geometry;

/// <summary>A span or isolated parameter where a spline tangent meets an angular tolerance.</summary>
/// <param name="Parameters">The source parameter or a span of constant qualifying angle.</param>
/// <param name="Side">The evaluation side at an isolated knot, or the witness side for a constant-angle span.</param>
/// <param name="AngularError">The acute angle to the specified axis, in radians.</param>
public readonly record struct SplineParallelTangent(ParameterInterval Parameters, SplineKnotSide Side, double AngularError);

public sealed partial class BSplineCurve
{
    /// <summary>Finds minima of the acute tangent angle to the supplied direction within its tolerance.</summary>
    /// <param name="direction">The finite, nonzero direction. Either tangent sense is accepted.</param>
    /// <param name="angleToleranceRadians">The maximum acute angle from zero through π/2 radians.</param>
    /// <param name="interval">The closed search range or the entire natural curve interval.</param>
    /// <param name="cancellationToken">Cancels between spans and root checks.</param>
    /// <returns>Qualifying points and constant-angle spans. At a knot, each adjoining span is tested from its own side.</returns>
    /// <remarks>Stationary samples whose speed is at most 10⁻¹² do not supply a tangent witness.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The direction, angle tolerance, or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">Data needed for the root search exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public SplineParallelTangent[] FindParallelTangents(Vector3d direction, double angleToleranceRadians = 1e-10,
        ParameterInterval? interval = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!direction.TryNormalizeDirection(out var axis))
            throw new ArgumentOutOfRangeException(nameof(direction));
        if (!(angleToleranceRadians >= 0 && angleToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
        var domain = interval ?? new ParameterInterval(DomainStart, DomainEnd);
        if (domain.Min < DomainStart || domain.Max > DomainEnd || !(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));

        var results = new List<SplineParallelTangent>();
        var refined = RefinePointQuerySpans(domain);
        for (var i = Degree; i < refined._controlPoints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var lo = refined._knots[i];
            var hi = refined._knots[i + 1];
            if (lo == hi)
                continue;
            var span = new ParameterInterval(lo, hi);
            var first = i - Degree;
            ReadOnlySpan<double> weights = refined._weights.Length == 0 ? [] : refined._weights.AsSpan(first, Degree + 1);
            var (velocity, _) = ReadVelocityNumerator(refined._controlPoints.AsSpan(first, Degree + 1), weights);
            if (velocity.Length == 1 && velocity[0] == default)
                continue;

            var slope = BuildAngularSlope(velocity, axis);
            if (slope.Length == 0)
            {
                // A nonzero velocity polynomial cannot vanish at more sites than its degree.
                var denominator = Math.Max(1, velocity.Length - 1);
                for (var sample = 0; sample <= denominator; sample++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var fraction = sample / (double)denominator;
                    var side = sample == denominator ? SplineKnotSide.Left : SplineKnotSide.Right;
                    if (!TryReadAngle(span.Evaluate(fraction), side, out var angle))
                        continue;
                    if (angle <= angleToleranceRadians)
                        results.Add(new(span, side, angle));
                    break;
                }
                continue;
            }

            var roots = IsolateBernsteinRoots(slope, 16 * PointQueryRoundoff, exactBoundaryZeros: true);
            var work = new double[slope.Length];
            var sign = ReadSlope(0, roots.Count == 0 ? 1 : roots[0]);
            if (sign > 0)
                Add(lo, SplineKnotSide.Right);
            for (var root = 0; root < roots.Count; root++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = roots[root];
                var after = ReadSlope(t, root + 1 < roots.Count ? roots[root + 1] : 1);
                var parameter = span.Evaluate(t);
                if (sign < 0 && after > 0 && parameter > lo && parameter < hi)
                    Add(parameter, SplineKnotSide.Right);
                sign = after;
            }
            if (sign < 0)
                Add(hi, SplineKnotSide.Left);

            double ReadSlope(double a, double b) => EvaluateBernstein(slope, double.Lerp(a, b, .5), work);
        }
        return results.ToArray();

        void Add(double parameter, SplineKnotSide side)
        {
            if (TryReadAngle(parameter, side, out var angle) && angle <= angleToleranceRadians)
                results.Add(new(new(parameter, parameter), side, angle));
        }

        bool TryReadAngle(double parameter, SplineKnotSide side, out double angle)
        {
            var derivative = EvaluateWithDerivative(parameter, side).Derivative;
            angle = 0;
            if (!derivative.TryGetLengthAndDirection(out var speed, out var tangent) || speed <= 1e-12)
                return false;
            angle = Math.Atan2(tangent.Cross(axis).Length, Math.Abs(tangent.Dot(axis)));
            return true;
        }
    }

    private static double[] BuildAngularSlope(Vector3d[] velocity, Vector3d axis)
    {
        if (velocity.Length == 1)
            return [];
        var cross = Array.ConvertAll(velocity, tangent => tangent.Cross(axis));
        var transverseScale = 0d;
        foreach (var vector in cross)
            transverseScale = Math.Max(transverseScale, vector.MaximumMagnitude);
        if (transverseScale == 0)
            return [];
        for (var i = 0; i < cross.Length; i++)
            cross[i] = cross[i].Divide(transverseScale);

        // The positive rational weights cancel in sin²(angle) = |Q × A|² / |Q|².
        // The numerator of the ratio's derivative locates its extrema on the span.
        var transverse = SquareNorm(cross);
        var total = SquareNorm(velocity);
        var slope = BernsteinPolynomial.Multiply(DifferentiateBernstein(transverse), total);
        var subtract = BernsteinPolynomial.Multiply(transverse, DifferentiateBernstein(total));
        var productScale = Math.Max(MaximumControlMagnitude(slope), MaximumControlMagnitude(subtract));
        for (var i = 0; i < slope.Length; i++)
            slope[i] -= subtract[i];
        var scale = MaximumControlMagnitude(slope);
        if (scale <= 64 * PointQueryRoundoff * productScale)
            return [];
        for (var i = 0; i < slope.Length; i++)
            slope[i] /= scale;
        return slope;
    }
}
