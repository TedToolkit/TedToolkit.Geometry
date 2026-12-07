// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the checked external flank, root fillet, and outline in solidcore/src/teeth/involute.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The checked radii, flank, and root fillet of an externally splined shaft.</summary>
public sealed class InvoluteShaftGeometry
{
    private readonly InvolutePitch _pitch;
    private readonly RackInvoluteFlank _flank;
    private readonly RackRootFillet _fillet;

    internal InvoluteShaftGeometry(InvolutePitch pitch, double rootRadius, double tipRadius, double formRadius,
        double pitchThickness, double tipHalfAngle, bool undercut, RackInvoluteFlank flank, RackRootFillet fillet, ParameterInterval flankDomain)
    {
        _pitch = pitch;
        _flank = flank;
        _fillet = fillet;
        RootRadius = rootRadius;
        TipRadius = tipRadius;
        FormRadius = formRadius;
        PitchThickness = pitchThickness;
        TipHalfAngle = tipHalfAngle;
        IsUndercut = undercut;
        FlankDomain = flankDomain;
    }

    /// <summary>The radius of the pitch circle in millimetres.</summary>
    public double PitchRadius => _pitch.PitchRadius;
    /// <summary>The radius of the base circle in millimetres.</summary>
    public double BaseRadius => _pitch.BaseRadius;
    /// <summary>The radius at which the flank meets the root fillet, in millimetres.</summary>
    public double FormRadius { get; }
    /// <summary>The radius of the root circle in millimetres.</summary>
    public double RootRadius { get; }
    /// <summary>The radius of the tip circle in millimetres.</summary>
    public double TipRadius { get; }
    /// <summary>The thickness of one tooth measured on the pitch circle, in millimetres.</summary>
    public double PitchThickness { get; }
    /// <summary>Half the angular width of one tooth at its tip, in radians.</summary>
    public double TipHalfAngle { get; }
    /// <summary>Whether the fillet cuts across the flank close to the base circle.</summary>
    public bool IsUndercut { get; }

    internal ParameterInterval FlankDomain { get; }
    internal RackInvoluteFlank Flank => _flank;
    internal RackRootFillet Fillet => _fillet;

    /// <summary>Gets half the tooth angle in radians at a radius on the working flank.</summary>
    /// <param name="radius">The radius between the form and tip circles, in millimetres.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius lies outside the flank, allowing relative endpoint roundoff of 1e-12.</exception>
    public double GetHalfAngleAt(double radius)
    {
        if (!(radius > FormRadius * (1 - 1e-12) && radius <= TipRadius * (1 + 1e-12)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        return _pitch.GetHalfAngle(PitchThickness, Math.Max(radius, BaseRadius));
    }

    internal ToothOutline CreateOutline(double tolerance)
    {
        var within = ToothOutline.GetCurveTolerance(tolerance);
        var fillet = ToothCurveSampling.Sample(_fillet.Evaluate, _fillet.GetEvaluationError, _fillet.GetDerivativeBounds,
            _fillet.RootRoll, _fillet.JoinRoll, within);
        var flank = ToothCurveSampling.Sample(_flank.Evaluate, _flank.GetEvaluationError, _flank.GetDerivativeBounds,
            FlankDomain.Min, FlankDomain.Max, within);
        var pieces = new List<ToothOutlinePiece>(6)
        {
            new ToothOutlinePiece.Polyline(Mirror(fillet), ToothOutlineRole.Fillet),
            new ToothOutlinePiece.Polyline(Mirror(flank), ToothOutlineRole.Flank),
            new ToothOutlinePiece.Arc(default, TipRadius, -TipHalfAngle, 2 * TipHalfAngle, ToothOutlineRole.Tip),
            new ToothOutlinePiece.Polyline([.. flank.Reverse()], ToothOutlineRole.Flank),
            new ToothOutlinePiece.Polyline([.. fillet.Reverse()], ToothOutlineRole.Fillet),
        };
        var rootSweep = Math.Tau / _pitch.ToothCount - 2 * _fillet.RootRoll;
        if (rootSweep > 1e-14)
            pieces.Add(new ToothOutlinePiece.Arc(default, RootRadius, _fillet.RootRoll, rootSweep, ToothOutlineRole.Root));
        return ToothOutline.Create(_pitch.ToothCount, [.. pieces], tolerance);
    }

    private static ImmutableArray<Point2d> Mirror(ImmutableArray<Point2d> points) => [.. points.Select(p => new Point2d(p.X, -p.Y))];
}
