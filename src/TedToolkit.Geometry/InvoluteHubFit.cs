// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts hub_for and spline_pair in solidcore/src/teeth/involute.rs.

namespace TedToolkit.Geometry;

/// <summary>Why a hub cannot fit a given external spline.</summary>
public enum InvoluteFitRefusal
{
    /// <summary>The hub geometry fits.</summary>
    None,
    /// <summary>The shaft geometry is invalid.</summary>
    ShaftGeometry,
    /// <summary>The side clearance is outside the supported nonnegative range.</summary>
    SideClearance,
    /// <summary>The hub addendum is outside the supported positive range.</summary>
    HubAddendum,
    /// <summary>The tip clearance is outside the supported positive range.</summary>
    TipClearance,
    /// <summary>The form clearance is outside the supported nonnegative range.</summary>
    FormClearance,
    /// <summary>The inward tips of the hub would extend into the shaft's root fillet allowance.</summary>
    HubReachesFillet,
    /// <summary>The proposed hub does not define a valid involute opening.</summary>
    HubGeometry,
    /// <summary>A hub root round reaches a shaft tip corner at the limit of angular play.</summary>
    HubRoundsReachTips,
}

/// <summary>The failed fit check and the underlying geometric refusal, when applicable.</summary>
/// <param name="Reason">The fit check that failed.</param>
/// <param name="ShaftRefusal">The underlying shaft failure when <paramref name="Reason"/> is a shaft failure.</param>
/// <param name="HubRefusal">The underlying hub failure when <paramref name="Reason"/> is a hub failure.</param>
public readonly record struct InvoluteFitFailure(InvoluteFitRefusal Reason, InvoluteShaftRefusal ShaftRefusal = InvoluteShaftRefusal.None,
    InvoluteHubRefusal HubRefusal = InvoluteHubRefusal.None);

/// <summary>The dimensional allowances of a matched involute shaft and hub.</summary>
/// <param name="SideClearance">The total play of both sides along the pitch circle, in millimetres.</param>
/// <param name="HubAddendum">The inward reach of the hub teeth from the pitch circle, in modules.</param>
/// <param name="TipClearance">The gap from the tips on the shaft to the roots in the hub, in millimetres.</param>
/// <param name="HubFilletRadius">The hub root-round radius in millimetres, or zero for sharp corners.</param>
/// <param name="FormClearance">The minimum radial clearance from the hub tips to the shaft's fillets, in millimetres.</param>
public readonly record struct InvoluteHubFit(double SideClearance, double HubAddendum, double TipClearance, double HubFilletRadius,
    double FormClearance)
{
    /// <summary>Tries to build a hub that clears the shaft's fillets and tips over its full angular play.</summary>
    /// <param name="shaft">The external spline to fit.</param>
    /// <param name="hub">The fitted hub profile on success.</param>
    /// <param name="failure">The dimension or geometric condition that prevented the fit.</param>
    public bool TryCreateHub(InvoluteShaftProfile shaft, out InvoluteHubProfile hub, out InvoluteFitFailure failure)
    {
        if (shaft.TryGetGeometry(out var cut, out var shaftRefusal))
            return TryCreateHub(shaft, cut, out hub, out failure);
        hub = default;
        failure = new(InvoluteFitRefusal.ShaftGeometry, ShaftRefusal: shaftRefusal);
        return false;
    }

    /// <summary>Builds the matched shaft and hub outlines with a common axis and rotation ratio of one.</summary>
    /// <param name="shaft">The external spline to fit.</param>
    /// <param name="tolerance">The chord tolerance for both outlines, in millimetres.</param>
    /// <exception cref="ArgumentException">The shaft or the hub geometry cannot satisfy the requested fit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside the supported range.</exception>
    /// <exception cref="ToothOutlineException">An outline fails a join or chord certificate.</exception>
    public ToothPair CreatePair(InvoluteShaftProfile shaft, double tolerance)
    {
        if (!shaft.TryGetGeometry(out var cut, out var shaftRefusal))
            throw new ArgumentException($"The shaft cannot define a spline tooth ({shaftRefusal}).", nameof(shaft));
        if (!TryCreateHub(shaft, cut, out var hub, out var failure))
            throw new ArgumentException($"The shaft and hub cannot satisfy the requested fit ({failure}).", nameof(shaft));
        ToothOutline.ValidateTolerance(tolerance);
        var first = new ToothPart(cut.CreateOutline(tolerance), ToothMaterialSide.Inside, default);
        var second = new ToothPart(hub.CreateOutline(tolerance), ToothMaterialSide.Outside, default);
        return new(first, second, 1, 0, Math.Tau / shaft.ToothCount);
    }

    internal bool TryCreateHub(InvoluteShaftProfile shaft, InvoluteShaftGeometry cut, out InvoluteHubProfile hub,
        out InvoluteFitFailure failure)
    {
        hub = default;
        failure = new(ValidateDimensions());
        if (failure.Reason != InvoluteFitRefusal.None)
            return false;
        var minor = cut.PitchRadius - HubAddendum * shaft.Module;
        if (!(minor >= cut.FormRadius + FormClearance))
        {
            failure = new(InvoluteFitRefusal.HubReachesFillet);
            return false;
        }
        var candidate = new InvoluteHubProfile(shaft.Module, shaft.ToothCount, shaft.PressureAngleDegrees,
            cut.PitchThickness + SideClearance, minor, cut.TipRadius + TipClearance, HubFilletRadius);
        if (!candidate.TryGetGeometry(out var formed, out var hubRefusal))
        {
            failure = new(InvoluteFitRefusal.HubGeometry, HubRefusal: hubRefusal);
            return false;
        }
        if (cut.TipRadius > formed.FormRadius && HubFilletRadius > 0)
        {
            var tip = cut.TipRadius;
            var center = formed.RootCenterRadius;
            var cosine = (tip * tip + center * center - HubFilletRadius * HubFilletRadius) / (2 * tip * center);
            var reach = Math.Acos(Math.Clamp(cosine, -1, 1));
            var play = SideClearance / (2 * cut.PitchRadius);
            if (!(cut.TipHalfAngle + play <= (formed.RootCenterAngle + reach) * (1 + 1e-12)))
            {
                failure = new(InvoluteFitRefusal.HubRoundsReachTips);
                return false;
            }
        }
        hub = candidate;
        return true;
    }

    private InvoluteFitRefusal ValidateDimensions()
    {
        if (!(SideClearance >= 0 && SideClearance <= ToothOutline.MaximumLength))
            return InvoluteFitRefusal.SideClearance;
        if (!(HubAddendum > 0 && HubAddendum <= 5))
            return InvoluteFitRefusal.HubAddendum;
        if (!(TipClearance > 0 && TipClearance <= ToothOutline.MaximumLength))
            return InvoluteFitRefusal.TipClearance;
        return FormClearance >= 0 && FormClearance <= ToothOutline.MaximumLength
            ? InvoluteFitRefusal.None : InvoluteFitRefusal.FormClearance;
    }
}
