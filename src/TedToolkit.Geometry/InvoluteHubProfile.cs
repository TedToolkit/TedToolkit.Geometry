// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Base and Internal::formed in solidcore/src/teeth/involute.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Why the dimensions of an involute hub fail to define a tooth space.</summary>
public enum InvoluteHubRefusal
{
    /// <summary>The tooth-space geometry was constructed.</summary>
    None,
    /// <summary>The module is outside the supported positive range.</summary>
    Module,
    /// <summary>The tooth count is outside the range from 3 to 2,000.</summary>
    ToothCount,
    /// <summary>The pressure angle must be above one degree and at most 50 degrees.</summary>
    PressureAngle,
    /// <summary>The pitch-circle space width is outside its supported positive range.</summary>
    SpaceWidth,
    /// <summary>The minor radius is outside its supported positive range.</summary>
    MinorRadius,
    /// <summary>The major radius is outside its supported positive range.</summary>
    MajorRadius,
    /// <summary>The fillet radius is outside its supported nonnegative range.</summary>
    FilletRadius,
    /// <summary>A space spans at least the full pitch.</summary>
    SpacesAsWideAsPitch,
    /// <summary>The hub tooth tips lie inside the involute base circle.</summary>
    TipsBelowBase,
    /// <summary>The root round cannot fit outside the minor circle.</summary>
    RootsInsideRound,
    /// <summary>Adjacent spaces meet at the hub tooth tips.</summary>
    SpacesMeetAtTips,
    /// <summary>The root rounds of a space overlap.</summary>
    RootRoundsOverlap,
}

/// <summary>The defining dimensions of a space in an involute hub, using millimetres and degrees.</summary>
/// <param name="Module">The pitch diameter divided by the tooth count.</param>
/// <param name="ToothCount">The number of teeth in the hub.</param>
/// <param name="PressureAngleDegrees">The pressure angle in degrees.</param>
/// <param name="PitchSpaceWidth">The width of a space measured along the pitch circle.</param>
/// <param name="MinorRadius">The radius of the inward tooth tips.</param>
/// <param name="MajorRadius">The radius of the roots.</param>
/// <param name="RootFilletRadius">The radius of the root rounds. Zero produces sharp corners.</param>
public readonly record struct InvoluteHubProfile(double Module, int ToothCount, double PressureAngleDegrees, double PitchSpaceWidth,
    double MinorRadius, double MajorRadius, double RootFilletRadius)
{
    private const double MaximumLength = 100_000;

    /// <summary>Builds the counterclockwise opening of the hub with its centreline on the positive X axis.</summary>
    /// <param name="tolerance">The positive chord tolerance in millimetres.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside the supported range.</exception>
    /// <exception cref="ArgumentException">The profile cannot define a tooth space.</exception>
    /// <exception cref="ToothOutlineException">The outline cannot be joined or proved at the requested tolerance.</exception>
    public ToothOutline CreateOutline(double tolerance)
    {
        ToothOutline.ValidateTolerance(tolerance);
        if (!TryGetGeometry(out var geometry, out var refusal))
            throw new ArgumentException($"The hub cannot define an involute tooth space ({refusal}).");

        var upper = geometry.UpperFlank.SamplePoints(ToothOutline.GetCurveTolerance(tolerance));
        var lower = ImmutableArray.CreateBuilder<Point2d>(upper.Length);
        var returningUpper = ImmutableArray.CreateBuilder<Point2d>(upper.Length);
        for (var i = 0; i < upper.Length; i++)
        {
            lower.Add(new(upper[i].X, -upper[i].Y));
            returningUpper.Add(upper[upper.Length - 1 - i]);
        }
        var rootAngle = geometry.RootCenterAngle;
        var center = ToothCurveSampling.PointOnCircle(default, geometry.RootCenterRadius, rootAngle);
        var centerRoll = geometry.UpperFlank.Domain.Max - RootFilletRadius;
        var roundSweep = Math.PI / 2 - Math.Atan(centerRoll / geometry.UpperFlank.BaseRadius);
        var pieces = new List<ToothOutlinePiece>(6)
        {
            new ToothOutlinePiece.Polyline(lower.MoveToImmutable(), ToothOutlineRole.Flank),
        };
        if (RootFilletRadius > 0)
            pieces.Add(new ToothOutlinePiece.Arc(new(center.X, -center.Y), RootFilletRadius, -rootAngle - roundSweep, roundSweep, ToothOutlineRole.Fillet));
        if (rootAngle > 1e-14)
            pieces.Add(new ToothOutlinePiece.Arc(default, MajorRadius, -rootAngle, 2 * rootAngle, ToothOutlineRole.Root));
        if (RootFilletRadius > 0)
            pieces.Add(new ToothOutlinePiece.Arc(center, RootFilletRadius, rootAngle, roundSweep, ToothOutlineRole.Fillet));
        pieces.Add(new ToothOutlinePiece.Polyline(returningUpper.MoveToImmutable(), ToothOutlineRole.Flank));
        pieces.Add(new ToothOutlinePiece.Arc(default, MinorRadius, geometry.TipHalfAngle,
            Math.Tau / ToothCount - 2 * geometry.TipHalfAngle, ToothOutlineRole.Tip));
        return ToothOutline.Create(ToothCount, [.. pieces], tolerance);
    }

    /// <summary>Tries to construct the upper flank and locate the circles and rounded root of a tooth space.</summary>
    /// <param name="geometry">The computed geometry on success, otherwise the default value.</param>
    /// <param name="refusal">The first failing dimension or geometric restriction.</param>
    public bool TryGetGeometry(out InvoluteHubGeometry geometry, out InvoluteHubRefusal refusal)
    {
        geometry = default;
        refusal = ValidateDimensions();
        if (refusal != InvoluteHubRefusal.None)
            return false;

        var pressure = double.DegreesToRadians(PressureAngleDegrees);
        var pitchRadius = Module * ToothCount / 2;
        var baseRadius = pitchRadius * Math.Cos(pressure);
        var rootCenterRadius = MajorRadius - RootFilletRadius;
        if (PitchSpaceWidth >= Math.PI * Module)
        {
            refusal = InvoluteHubRefusal.SpacesAsWideAsPitch;
            return false;
        }
        if (MinorRadius < baseRadius)
        {
            refusal = InvoluteHubRefusal.TipsBelowBase;
            return false;
        }
        if (!(rootCenterRadius > MinorRadius))
        {
            refusal = InvoluteHubRefusal.RootsInsideRound;
            return false;
        }

        var baseSquared = baseRadius * baseRadius;
        var baseHalfAngle = PitchSpaceWidth / (2 * pitchRadius) + InvoluteGeometry.EvaluateFunction(pressure);
        var tipRoll = Math.Sqrt(Math.Max(0, MinorRadius * MinorRadius - baseSquared));
        var rootCenterRoll = Math.Sqrt(Math.Max(0, rootCenterRadius * rootCenterRadius - baseSquared));
        var tipHalfAngle = baseHalfAngle - UnwoundAngle(tipRoll, baseRadius);
        if (!(tipHalfAngle < Math.PI / ToothCount))
        {
            refusal = InvoluteHubRefusal.SpacesMeetAtTips;
            return false;
        }
        var rootCenterAngle = baseHalfAngle - RootFilletRadius / baseRadius - UnwoundAngle(rootCenterRoll, baseRadius);
        if (!(rootCenterAngle >= 0))
        {
            refusal = InvoluteHubRefusal.RootRoundsOverlap;
            return false;
        }
        var rootRoll = rootCenterRoll + RootFilletRadius;
        geometry = new(pitchRadius, double.Hypot(baseRadius, rootRoll), tipHalfAngle, rootCenterRadius, rootCenterAngle,
            new(baseRadius, baseHalfAngle, tipRoll, rootRoll));
        return true;
    }

    private InvoluteHubRefusal ValidateDimensions()
    {
        if (!(Module > 0 && Module <= 1_000))
            return InvoluteHubRefusal.Module;
        if (ToothCount is < 3 or > 2_000)
            return InvoluteHubRefusal.ToothCount;
        if (!(PressureAngleDegrees > 1 && PressureAngleDegrees <= 50))
            return InvoluteHubRefusal.PressureAngle;
        if (!(PitchSpaceWidth > 0 && PitchSpaceWidth <= MaximumLength))
            return InvoluteHubRefusal.SpaceWidth;
        if (!(MinorRadius > 0 && MinorRadius <= MaximumLength))
            return InvoluteHubRefusal.MinorRadius;
        if (!(MajorRadius > 0 && MajorRadius <= MaximumLength))
            return InvoluteHubRefusal.MajorRadius;
        return RootFilletRadius >= 0 && RootFilletRadius <= MaximumLength ? InvoluteHubRefusal.None : InvoluteHubRefusal.FilletRadius;
    }

    private static double UnwoundAngle(double length, double radius)
    {
        var ratio = length / radius;
        return ratio - Math.Atan(ratio);
    }
}

/// <summary>The circles, endpoint angles, and upper involute of one hub tooth space.</summary>
/// <param name="PitchRadius">The radius of the pitch circle in millimetres.</param>
/// <param name="FormRadius">The radius at which the flank meets the root round.</param>
/// <param name="TipHalfAngle">The half-angle of the space at the inward tooth tips, in radians.</param>
/// <param name="RootCenterRadius">The radial position of the upper root round's center.</param>
/// <param name="RootCenterAngle">The angle of the upper root round's center from the midline, in radians.</param>
/// <param name="UpperFlank">The involute from the minor circle to the root corner.</param>
public readonly record struct InvoluteHubGeometry(double PitchRadius, double FormRadius, double TipHalfAngle, double RootCenterRadius,
    double RootCenterAngle, InvoluteHubFlank2d UpperFlank);
