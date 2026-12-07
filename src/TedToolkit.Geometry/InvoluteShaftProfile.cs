// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Base, Cut, and External in solidcore/src/teeth/involute.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Why a rack-shaped tool cannot produce a requested external spline tooth.</summary>
public enum InvoluteShaftRefusal
{
    /// <summary>The tooth geometry was constructed.</summary>
    None,
    /// <summary>The module is outside the supported positive range.</summary>
    Module,
    /// <summary>The tooth count is outside the range from 3 to 2,000.</summary>
    ToothCount,
    /// <summary>The pressure angle is outside the supported range.</summary>
    PressureAngle,
    /// <summary>The addendum is outside the supported positive range.</summary>
    Addendum,
    /// <summary>The dedendum is outside the supported positive range.</summary>
    Dedendum,
    /// <summary>The profile shift is outside the supported range.</summary>
    Shift,
    /// <summary>The tool tip radius is outside the supported nonnegative range.</summary>
    ToolTipRadius,
    /// <summary>The tooth thinning is outside the supported range.</summary>
    Thinning,
    /// <summary>The tooth thickness is nonpositive or reaches the full pitch.</summary>
    ToothThickness,
    /// <summary>The tip round of the tool reaches the rolling line.</summary>
    RootAboveTipRound,
    /// <summary>The tooth root reaches the shaft axis.</summary>
    RootInsideAxis,
    /// <summary>The tool's tip rounds overlap.</summary>
    TipRoundsOverlap,
    /// <summary>The undercut does not give a matching fillet and flank point.</summary>
    FilletMissesFlank,
    /// <summary>The two root fillets of the same tooth meet.</summary>
    CutThrough,
    /// <summary>Root fillets of adjacent teeth cross.</summary>
    FilletsCross,
    /// <summary>The separation of the fillets could not be proved.</summary>
    SeparationUnproved,
    /// <summary>The tip circle leaves no working involute flank.</summary>
    NoFlankLeft,
    /// <summary>The tooth comes to a point below its tip circle.</summary>
    PointedBelowTip,
}

/// <summary>The dimensions of an external splined shaft cut by a rounded rack-shaped tool.</summary>
/// <param name="Module">The pitch diameter divided by the tooth count, in millimetres.</param>
/// <param name="ToothCount">The number of teeth from 3 to 2,000.</param>
/// <param name="PressureAngleDegrees">The angle of the rack flank in degrees, above 1 and at most 50.</param>
/// <param name="Addendum">The unshifted tooth height above the pitch circle in modules.</param>
/// <param name="Dedendum">The unshifted tooth depth below the pitch circle in modules.</param>
/// <param name="Shift">The outward shift of the cutting rack in modules.</param>
/// <param name="ToolTipRadius">The radius of the rack's tip round in modules, or zero for a sharp tool.</param>
/// <param name="Thinning">The millimetres removed from tooth thickness along the pitch circle.</param>
public readonly record struct InvoluteShaftProfile(double Module, int ToothCount, double PressureAngleDegrees, double Addendum,
    double Dedendum, double Shift, double ToolTipRadius, double Thinning)
{
    /// <summary>Tries to solve the rack cut, including any undercut and the separation of the root fillets.</summary>
    /// <param name="geometry">The checked cutting geometry on success.</param>
    /// <param name="refusal">The first failed dimension, contact, or separation check.</param>
    public bool TryGetGeometry([NotNullWhen(true)] out InvoluteShaftGeometry? geometry, out InvoluteShaftRefusal refusal)
    {
        geometry = null;
        refusal = ValidateDimensions();
        if (refusal != InvoluteShaftRefusal.None)
            return false;

        var pitch = InvolutePitch.Create(Module, ToothCount, PressureAngleDegrees);
        var thickness = pitch.CircularPitch / 2 + 2 * Shift * Module * (pitch.Sine / pitch.Cosine) - Thinning;
        if (!(thickness > 0 && thickness < pitch.CircularPitch))
        {
            refusal = InvoluteShaftRefusal.ToothThickness;
            return false;
        }
        var depth = (Dedendum - Shift) * Module;
        var toolRadius = ToolTipRadius * Module;
        var toolAcross = toolRadius - depth;
        if (!(toolAcross < 0))
        {
            refusal = InvoluteShaftRefusal.RootAboveTipRound;
            return false;
        }
        var rootRadius = pitch.PitchRadius - depth;
        if (!(rootRadius > 1e-9 * Module))
        {
            refusal = InvoluteShaftRefusal.RootInsideAxis;
            return false;
        }
        var toolAlong = thickness / 2 + (toolRadius - toolAcross * pitch.Sine) / pitch.Cosine;
        if (toolAlong > pitch.CircularPitch / 2 * (1 + 1e-12))
        {
            refusal = InvoluteShaftRefusal.TipRoundsOverlap;
            return false;
        }

        var rootRoll = toolAlong / pitch.PitchRadius;
        var joinHeight = toolAcross - toolRadius * pitch.Sine;
        var joinRoll = (toolAlong - toolAcross * pitch.Cosine / pitch.Sine) / pitch.PitchRadius;
        var fillet = new RackRootFillet(pitch.PitchRadius, toolAlong, toolAcross, toolRadius, ToothCount, rootRoll, joinRoll);
        var flank = new RackInvoluteFlank(pitch.PitchRadius, thickness, pitch.Sine, pitch.Cosine);
        var undercut = joinHeight < -pitch.PitchRadius * pitch.Sine * pitch.Sine - 1e-12 * pitch.PitchRadius;
        if (undercut)
        {
            if (!TryFindUndercut(pitch, thickness, flank, fillet, out joinRoll, out joinHeight))
            {
                refusal = InvoluteShaftRefusal.FilletMissesFlank;
                return false;
            }
            fillet = fillet with { JoinRoll = joinRoll };
        }
        refusal = fillet.CheckSeparation();
        if (refusal != InvoluteShaftRefusal.None)
            return false;

        var formRadius = ToothCurveSampling.Distance(default, flank.Evaluate(joinHeight));
        var tipRadius = pitch.PitchRadius + (Addendum + Shift) * Module;
        if (!(tipRadius > formRadius * (1 + 1e-12) && tipRadius > pitch.BaseRadius))
        {
            refusal = InvoluteShaftRefusal.NoFlankLeft;
            return false;
        }
        var tipHeight = pitch.GetFlankHeight(tipRadius);
        var tip = flank.Evaluate(tipHeight);
        var tipHalfAngle = Math.Atan2(tip.Y, tip.X);
        if (!(tipHalfAngle > 0))
        {
            refusal = InvoluteShaftRefusal.PointedBelowTip;
            return false;
        }
        geometry = new(pitch, rootRadius, tipRadius, formRadius, thickness, tipHalfAngle, undercut, flank, fillet, new(joinHeight, tipHeight));
        return true;
    }

    /// <summary>Builds the checked counterclockwise outline of the external shaft.</summary>
    /// <param name="tolerance">The positive chord tolerance in millimetres.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside the supported range.</exception>
    /// <exception cref="ArgumentException">The rack cannot cut the requested tooth profile.</exception>
    /// <exception cref="ToothOutlineException">The outline cannot be joined or proved at the requested tolerance.</exception>
    public ToothOutline CreateOutline(double tolerance)
    {
        ToothOutline.ValidateTolerance(tolerance);
        if (!TryGetGeometry(out var geometry, out var refusal))
            throw new ArgumentException($"The rack cannot cut the requested spline tooth ({refusal}).");
        return geometry.CreateOutline(tolerance);
    }

    private static bool TryFindUndercut(InvolutePitch pitch, double thickness, RackInvoluteFlank flank, RackRootFillet fillet,
        out double roll, out double flankHeight)
    {
        const int scanSteps = 4_096;
        roll = 0;
        flankHeight = 0;
        var inside = fillet.RootRoll;
        if (IsOutside(inside))
            return false;
        var first = 1;
        var step = fillet.JoinRoll - fillet.RootRoll;
        var outside = fillet.RootRoll + step / scanSteps;
        while (first <= scanSteps && !IsOutside(outside))
        {
            inside = outside;
            first++;
            outside = fillet.RootRoll + step * first / scanSteps;
        }
        if (first > scanSteps)
            return false;

        for (var i = 0; i < 200; i++)
        {
            var middle = 0.5 * (inside + outside);
            if (middle == inside || middle == outside)
                break;
            if (IsOutside(middle))
                outside = middle;
            else
                inside = middle;
        }
        var filletPoint = fillet.Evaluate(outside);
        var height = pitch.GetFlankHeight(ToothCurveSampling.Distance(default, filletPoint));
        if (ToothCurveSampling.Distance(filletPoint, flank.Evaluate(height)) > 1e-9 * (1 + pitch.PitchRadius))
            return false;
        roll = outside;
        flankHeight = height;
        return true;

        bool IsOutside(double parameter)
        {
            var point = fillet.Evaluate(parameter);
            var radius = ToothCurveSampling.Distance(default, point);
            return radius >= pitch.BaseRadius && double.IsFinite(radius) && Math.Atan2(point.Y, point.X) >= pitch.GetHalfAngle(thickness, radius);
        }
    }

    private InvoluteShaftRefusal ValidateDimensions()
    {
        if (!(Module > 0 && Module <= 1_000))
            return InvoluteShaftRefusal.Module;
        if (ToothCount is < 3 or > 2_000)
            return InvoluteShaftRefusal.ToothCount;
        if (!(PressureAngleDegrees > 1 && PressureAngleDegrees <= 50))
            return InvoluteShaftRefusal.PressureAngle;
        if (!(Addendum > 0 && Addendum <= 5))
            return InvoluteShaftRefusal.Addendum;
        if (!(Dedendum > 0 && Dedendum <= 5))
            return InvoluteShaftRefusal.Dedendum;
        if (!(Shift > -5 && Shift <= 5))
            return InvoluteShaftRefusal.Shift;
        if (!(ToolTipRadius >= 0 && ToolTipRadius <= 5))
            return InvoluteShaftRefusal.ToolTipRadius;
        return Thinning > -ToothOutline.MaximumLength && Thinning <= ToothOutline.MaximumLength
            ? InvoluteShaftRefusal.None : InvoluteShaftRefusal.Thinning;
    }
}

internal readonly record struct InvolutePitch(double PitchRadius, double BaseRadius, double CircularPitch, double Sine, double Cosine,
    double PressureInvolute, int ToothCount)
{
    internal static InvolutePitch Create(double module, int teeth, double pressureAngleDegrees)
    {
        var angle = double.DegreesToRadians(pressureAngleDegrees);
        var (sine, cosine) = Math.SinCos(angle);
        var radius = module * teeth / 2;
        return new(radius, radius * cosine, Math.PI * module, sine, cosine, InvoluteGeometry.EvaluateFunction(angle), teeth);
    }

    internal double GetFlankHeight(double radius) =>
        -PitchRadius * Sine * Sine + Sine * Math.Sqrt(Math.Max(0, radius * radius - BaseRadius * BaseRadius));

    internal double GetHalfAngle(double thickness, double radius)
    {
        var ratio = Math.Sqrt(radius * radius - BaseRadius * BaseRadius) / BaseRadius;
        return thickness / (2 * PitchRadius) + PressureInvolute - (ratio - Math.Atan(ratio));
    }
}
