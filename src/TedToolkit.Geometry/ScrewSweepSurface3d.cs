// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ScrewMotion and screw_partials in SolidCore's surface/procedural_sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A profile rotated about an axis and translated along it by a signed pitch per turn.</summary>
/// <remarks>U is the physical angle in radians. V is the original profile parameter.</remarks>
public sealed partial class ScrewSweepSurface3d : ISurface3d
{
    private readonly double _risePerRadian;

    /// <summary>Creates the exact definition of a screw sweep.</summary>
    /// <param name="profile">The original profile in model coordinates.</param>
    /// <param name="axisOrigin">A point on the axis of rotation.</param>
    /// <param name="axisDirection">The axis direction, which will be normalized.</param>
    /// <param name="pitch">The signed rise per complete turn. It must be finite and nonzero.</param>
    /// <param name="angleDomain">The finite interval of angles with positive width.</param>
    /// <param name="radialLaw">Optional profile displacement perpendicular to the axis before rotation.</param>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The axis, angle domain, or radial direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The pitch is zero or nonfinite.</exception>
    public ScrewSweepSurface3d(BSplineCurve profile, Point3d axisOrigin, Vector3d axisDirection, double pitch,
        ParameterInterval angleDomain, RadialSweepLaw? radialLaw = null)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (!axisOrigin.IsFinite)
            throw new ArgumentException("The screw axis needs a finite origin.", nameof(axisOrigin));
        if (!axisDirection.TryNormalizeDirection(out var axis))
            throw new ArgumentException("The screw axis needs a finite nonzero direction.", nameof(axisDirection));
        if (pitch == 0 || !double.IsFinite(pitch))
            throw new ArgumentOutOfRangeException(nameof(pitch));
        if (!(angleDomain.Min < angleDomain.Max) || !double.IsFinite(angleDomain.Max - angleDomain.Min))
            throw new ArgumentException("The screw needs a finite positive angle interval.", nameof(angleDomain));
        if (radialLaw is not null && Math.Abs(axis.Dot(radialLaw.Direction)) > 1e-10)
            throw new ArgumentException("The displacement direction must be perpendicular to the screw axis.", nameof(radialLaw));

        Profile = profile;
        AxisOrigin = axisOrigin;
        AxisDirection = axis;
        Pitch = pitch;
        DomainU = angleDomain;
        RadialLaw = radialLaw;
        _risePerRadian = pitch / Math.Tau;
    }

    /// <summary>Gets the original profile in model coordinates.</summary>
    public BSplineCurve Profile { get; }

    /// <summary>Gets the reference point on the axis of rotation.</summary>
    public Point3d AxisOrigin { get; }

    /// <summary>Gets the unit axis of rotation.</summary>
    public Vector3d AxisDirection { get; }

    /// <summary>Gets the signed rise per complete turn.</summary>
    public double Pitch { get; }

    /// <summary>Gets the angle domain in radians.</summary>
    public ParameterInterval DomainU { get; }

    /// <summary>Gets the profile parameter domain.</summary>
    public ParameterInterval DomainV => new(Profile.DomainStart, Profile.DomainEnd);

    /// <summary>Gets the optional displacement before rotation.</summary>
    public RadialSweepLaw? RadialLaw { get; }

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v)
    {
        ValidateAngle(u);
        return EvaluateAngle(u, v);
    }

    internal Point3d EvaluateAngle(double u, double v)
    {
        var point = Profile.Evaluate(v);
        var (shift, _) = GetShift(u, SplineKnotSide.Right);
        if (u == 0)
            return point.Along(shift, 1);
        var (sin, cos) = Math.SinCos(u);
        var arm = Rotate(point.OffsetFrom(AxisOrigin).Add(shift), sin, cos);
        return AxisOrigin.Along(arm.Add(AxisDirection.Scale(_risePerRadian * u)), 1);
    }

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the screw definition with explicit sides at law stations and profile knots.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An angle or profile parameter is outside its domain.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        ValidateAngle(u);
        var side = u == DomainU.Min ? SplineKnotSide.Right : u == DomainU.Max ? SplineKnotSide.Left : sideU;
        return EvaluateAngleWithDerivatives(u, v, side, sideV);
    }

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateAngleWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        var (point, tangent) = Profile.EvaluateWithDerivative(v, sideV);
        var (sin, cos) = Math.SinCos(u);
        var (shift, shiftRate) = GetShift(u, sideU);
        var arm = Rotate(point.OffsetFrom(AxisOrigin).Add(shift), sin, cos);
        var position = u == 0 ? point.Along(shift, 1) : AxisOrigin.Along(arm.Add(AxisDirection.Scale(_risePerRadian * u)), 1);
        var speed = AxisDirection.Cross(arm).Add(Rotate(shiftRate, sin, cos)).Add(AxisDirection.Scale(_risePerRadian));
        return (position, speed, Rotate(tangent, sin, cos));
    }

    /// <summary>Gets the rigid transform from the original profile to the section at the angle.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle is outside the angle domain.</exception>
    public Transform3d GetPlacement(double angle)
    {
        ValidateAngle(angle);
        var (shift, _) = GetShift(angle, SplineKnotSide.Right);
        var (sin, cos) = Math.SinCos(angle);
        var translation = AxisOrigin.OffsetFrom(default).Subtract(Rotate(AxisOrigin.OffsetFrom(default), sin, cos))
            .Add(Rotate(shift, sin, cos)).Add(AxisDirection.Scale(_risePerRadian * angle));
        return new(translation.AsPoint(), Rotate(new(1, 0, 0), sin, cos),
            Rotate(new(0, 1, 0), sin, cos), Rotate(new(0, 0, 1), sin, cos));
    }

    private (Vector3d Shift, Vector3d Rate) GetShift(double angle, SplineKnotSide side)
    {
        if (RadialLaw is not { } law)
            return default;
        var (offset, rate) = law.Evaluate(angle, side);
        return (law.Direction.Scale(offset), law.Direction.Scale(rate));
    }

    private Vector3d Rotate(Vector3d vector, double sin, double cos) =>
        vector.Scale(cos).Add(AxisDirection.Cross(vector).Scale(sin))
            .Add(AxisDirection.Scale(AxisDirection.Dot(vector) * (1 - cos)));

    private void ValidateAngle(double angle)
    {
        if (!(DomainU.Min <= angle && angle <= DomainU.Max))
            throw new ArgumentOutOfRangeException(nameof(angle));
    }
}
