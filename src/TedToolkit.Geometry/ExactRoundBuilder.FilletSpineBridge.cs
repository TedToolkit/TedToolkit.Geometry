// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts step_back and blend_curve from blend/fillet_solver/curve_blend_sih.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The two trimmed centerline pieces and the cubic bridge in traversal order.</summary>
public sealed record FilletSpineBridge(BSplineCurve Previous, BSplineCurve Bridge, BSplineCurve Next);

/// <summary>Identifies the step or construction that prevented smoothing a fillet centerline.</summary>
public abstract record FilletSpineBridgeFailure
{
    private FilletSpineBridgeFailure() { }

    /// <summary>The supplied rail tangent has length at most 1e-12 at the given crossing parameter.</summary>
    public sealed record RailTangentZero(double Parameter) : FilletSpineBridgeFailure;
    /// <summary>The step leaves no positive-width centerline interval.</summary>
    public sealed record EmptyTrim : FilletSpineBridgeFailure;
    /// <summary>Trimming, interpolating or inserting the bridge knots did not produce finite compatible splines.</summary>
    public sealed record CurveConstructionFailed : FilletSpineBridgeFailure;
}

public static partial class ExactRoundBuilder
{
    /// <summary>Steps back from a solved rail crossing and builds the cubic bridge between the adjacent fillet centerlines.</summary>
    /// <param name="previous">The existing centerline, traversed with increasing parameter.</param>
    /// <param name="next">The incoming centerline, traversed with increasing parameter.</param>
    /// <param name="previousCrossing">The solved parameter and unnormalized spatial rail tangent on the previous piece.</param>
    /// <param name="nextCrossing">The solved parameter and unnormalized spatial rail tangent on the next piece.</param>
    /// <param name="stepDistance">The nonnegative model-space setback, typically the solver radius times its step-back factor.</param>
    /// <param name="result">The trimmed splines and the bridge on [0,1], or null on failure.</param>
    /// <param name="failure">The step or construction failure, or null on success.</param>
    /// <param name="bridgeKnots">Internal knots to insert. An empty span uses the nine native stations at tenths.</param>
    public static bool TryCreateFilletSpineBridge(BSplineCurve previous, BSplineCurve next,
        (double Parameter, Vector3d Tangent) previousCrossing, (double Parameter, Vector3d Tangent) nextCrossing,
        double stepDistance, [NotNullWhen(true)] out FilletSpineBridge? result,
        out FilletSpineBridgeFailure? failure, ReadOnlySpan<double> bridgeKnots = default)
    {
        ArgumentNullException.ThrowIfNull(previous);
        ArgumentNullException.ThrowIfNull(next);
        if (!(stepDistance >= 0 && double.IsFinite(stepDistance)))
            throw new ArgumentOutOfRangeException(nameof(stepDistance));
        if (!(previousCrossing.Parameter >= previous.DomainStart && previousCrossing.Parameter <= previous.DomainEnd) ||
            !previousCrossing.Tangent.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(previousCrossing));
        if (!(nextCrossing.Parameter >= next.DomainStart && nextCrossing.Parameter <= next.DomainEnd) ||
            !nextCrossing.Tangent.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(nextCrossing));
        result = null;
        var oldSpeed = previousCrossing.Tangent.Length;
        var newSpeed = nextCrossing.Tangent.Length;
        if (oldSpeed <= 1e-12 || newSpeed <= 1e-12)
        {
            failure = new FilletSpineBridgeFailure.RailTangentZero(oldSpeed <= 1e-12
                ? previousCrossing.Parameter : nextCrossing.Parameter);
            return false;
        }
        var from = previousCrossing.Parameter - stepDistance / oldSpeed;
        if (from <= previous.DomainStart)
            from = double.Lerp(previous.DomainStart, previousCrossing.Parameter, .5);
        var to = nextCrossing.Parameter + stepDistance / newSpeed;
        if (to >= next.DomainEnd)
            to = double.Lerp(nextCrossing.Parameter, next.DomainEnd, .5);
        if (!(from > previous.DomainStart && to < next.DomainEnd))
        {
            failure = new FilletSpineBridgeFailure.EmptyTrim();
            return false;
        }
        failure = new FilletSpineBridgeFailure.CurveConstructionFailed();
        try
        {
            var left = previous.Trim(new(previous.DomainStart, from));
            var right = next.Trim(new(to, next.DomainEnd));
            var (p, d) = left.EvaluateWithDerivative(left.DomainEnd, SplineKnotSide.Left);
            var (q, v) = right.EvaluateWithDerivative(right.DomainStart, SplineKnotSide.Left);
            if (!d.TryUnitize(out var first) || !v.TryUnitize(out var last))
                return false;
            // FairBlendCurveDerivatives chooses the smallest positive solution of |chord + t*delta| = t.
            var chord = q.OffsetFrom(p);
            var delta = last.Scale(-1).Subtract(first);
            var roots = PolynomialRoots.SolveQuadratic(chord.Dot(chord), 2 * chord.Dot(delta), delta.Dot(delta) - 1, 1e-12);
            var distance = roots.Count switch
            {
                1 => roots.First,
                2 when roots.First < 0 => roots.Second,
                2 when roots.Second < 0 => roots.First,
                2 => Math.Min(roots.First, roots.Second),
                _ => 0,
            };
            if (distance > 0)
            {
                d = d.Scale(3 * distance / d.Length);
                v = v.Scale(3 * distance / v.Length);
            }
            var bridge = BSplineCurve.Interpolate([p, q], 3, SplineInterpolationParameterization.Uniform, [d], [v]);
            bridge = bridgeKnots.IsEmpty
                ? bridge.InsertKnots([.1, .2, .3, .4, .5, .6, .7, .8, .9])
                : bridge.InsertKnots(bridgeKnots);
            result = new(left, bridge, right);
            failure = null;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }
}
