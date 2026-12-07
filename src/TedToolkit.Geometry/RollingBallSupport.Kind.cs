// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts support-kind continuation in SolidCore's blend/fillet_section/certificate.rs.

namespace TedToolkit.Geometry;

/// <summary>The analytic geometry represented by a rolling-ball support's spline form.</summary>
public enum RollingBallSplineKind
{
    /// <summary>A free-form spline with a bounded parameter domain.</summary>
    Free,
    /// <summary>A plane.</summary>
    Plane,
    /// <summary>A cylinder.</summary>
    Cylinder,
    /// <summary>A cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
    /// <summary>A linear extrusion.</summary>
    Extrusion,
}

public readonly partial record struct RollingBallSupport
{
    private SplineSupportGeometry? SplineGeometry { get; init; }

    /// <summary>Gets the validated analytic kind associated with the spline support.</summary>
    public RollingBallSplineKind SplineKind =>
        SplineGeometry is { } geometry && ReferenceEquals(geometry.Form, Surface) ? geometry.Kind : RollingBallSplineKind.Free;

    internal SurfaceBoundarySides ContinuedSides => SplineKind == RollingBallSplineKind.Free ? default : SplineGeometry!.Sides;
    internal Frame3d? ConeAxis => SplineKind == RollingBallSplineKind.Cone ? SplineGeometry!.Axis : null;

    /// <summary>Creates a support with a validated analytic kind in the spline's original UV chart.</summary>
    /// <param name="form">The spline evaluated at the contact seed parameters.</param>
    /// <param name="signedOffset">The distance along the spline's natural normal to the ball center.</param>
    /// <param name="kind">The analytic kind the form must represent.</param>
    /// <param name="extrusionAxis">The parameter of the linear displacement for an extrusion.</param>
    /// <returns>A support retaining its original form and certified continuation directions.</returns>
    /// <exception cref="ArgumentNullException">The spline form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The kind or axis is invalid.</exception>
    /// <exception cref="ArgumentException">The form does not represent the requested kind.</exception>
    public static RollingBallSupport FromSplineForm(BSplineSurface form, double signedOffset, RollingBallSplineKind kind,
        SurfaceParameterAxis extrusionAxis = SurfaceParameterAxis.V)
    {
        ArgumentNullException.ThrowIfNull(form);
        if (!Enum.IsDefined(kind))
            throw new ArgumentOutOfRangeException(nameof(kind));
        if (!Enum.IsDefined(extrusionAxis))
            throw new ArgumentOutOfRangeException(nameof(extrusionAxis));
        if (kind == RollingBallSplineKind.Free)
            return new(form, signedOffset);

        SurfaceBoundarySides sides;
        Frame3d? coneAxis = null;
        if (kind == RollingBallSplineKind.Plane)
        {
            if (!form.IsPlanar())
                throw new ArgumentException("The spline is not a plane.", nameof(form));
            sides = ReadLinearSides(form);
        }
        else if (kind == RollingBallSplineKind.Extrusion)
        {
            if (!IsLinearExtrusion(form, extrusionAxis == SurfaceParameterAxis.U))
                throw new ArgumentException("The spline is not linear in the requested extrusion direction.", nameof(form));
            sides = extrusionAxis == SurfaceParameterAxis.U
                ? SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU
                : SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV;
        }
        else
        {
            var analytic = form.RecognizeAnalyticSupport(0);
            sides = kind switch
            {
                RollingBallSplineKind.Cylinder when analytic is CylinderSurface3d => ReadLinearSides(form),
                RollingBallSplineKind.Cone when analytic is ConeSurface3d => ReadLinearSides(form),
                RollingBallSplineKind.Sphere when analytic is SphereSurface3d => SurfaceBoundarySides.None,
                RollingBallSplineKind.Torus when analytic is TorusSurface3d => SurfaceBoundarySides.None,
                _ => throw new ArgumentException("The spline does not represent the requested analytic support.", nameof(form)),
            };
            if (analytic is ConeSurface3d cone)
                coneAxis = cone.Frame;
        }

        return new(form, signedOffset) { SplineGeometry = new(form, kind, sides, coneAxis) };
    }

    private static SurfaceBoundarySides ReadLinearSides(BSplineSurface form)
    {
        var sides = SurfaceBoundarySides.None;
        if (form.DegreeU == 1)
            sides |= SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU;
        if (form.DegreeV == 1)
            sides |= SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV;
        return sides;
    }

    private static bool IsLinearExtrusion(BSplineSurface form, bool alongU)
    {
        if (alongU ? form.DegreeU != 1 || form.ControlPointCountU != 2 : form.DegreeV != 1 || form.ControlPointCountV != 2)
            return false;
        var points = form.ControlPoints;
        var weights = form.Weights;
        var offset = alongU ? form.ControlPointCountV : 1;
        var stride = alongU ? 1 : 2;
        var translation = points[offset].OffsetFrom(points[0]);
        if (!(translation.Length > 0 && translation.IsFinite))
            return false;
        for (var i = 0; i < points.Length / 2; i++)
        {
            var a = i * stride;
            var b = a + offset;
            if (!weights.IsEmpty && weights[a] != weights[b])
                return false;
            var displacement = points[b].OffsetFrom(points[a]);
            var scale = Math.Max(translation.MaximumMagnitude, displacement.MaximumMagnitude);
            if (displacement.Subtract(translation).MaximumMagnitude > scale * (16 * 2.220446049250313e-16))
                return false;
        }
        return true;
    }

    private sealed record SplineSupportGeometry(BSplineSurface Form, RollingBallSplineKind Kind, SurfaceBoundarySides Sides, Frame3d? Axis);
}
