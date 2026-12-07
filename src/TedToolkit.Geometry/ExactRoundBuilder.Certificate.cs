// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ExactRound::supports_distance in surface/procedural_blend/exact.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Checks the entire spline form against the exact surface derived from its defining supports.</summary>
    /// <param name="definition">The exact round classification, supports, signed offsets, and tolerance.</param>
    /// <param name="form">The candidate spline in its authored chart.</param>
    /// <returns>True when the defining supports give the stated class and the spline form agrees with it.</returns>
    /// <exception cref="NotSupportedException">The exact construction has no supported certification path.</exception>
    public static bool CertifyExactRoundForm(ExactRoundFaceLabel definition, BSplineSurface form) =>
        CertifyExactRoundForm(definition, form, out _);

    internal static bool CertifyExactRoundForm(ExactRoundFaceLabel definition, BSplineSurface form,
        out AnalyticSurfaceDefinition.Torus? torus)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(form);
        torus = null;
        var tolerance = definition.ClassificationTolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !definition.ClassificationCenter.IsFinite ||
            ReadRoundContact(definition.First) is not { } first || ReadRoundContact(definition.Second) is not { } second ||
            !double.IsFinite(first.SignedOffset) || !double.IsFinite(second.SignedOffset))
            return false;
        if (definition.Class == ExactRoundClass.Chord)
            return CertifyExactChord(definition, form, first, second);
        if (definition.Sagitta != 0 || !(definition.Radius > 0 && double.IsFinite(definition.Radius)) ||
            Math.Abs(Math.Abs(first.SignedOffset) - definition.Radius) > tolerance ||
            Math.Abs(Math.Abs(second.SignedOffset) - definition.Radius) > tolerance)
            return false;

        return definition.Class switch
        {
            ExactRoundClass.Circle => CertifyExactCircle(definition, form, first, second, out torus),
            ExactRoundClass.Line => CertifyExactLine(definition, form, first, second),
            ExactRoundClass.Point => CertifyExactPoint(definition, form, first, second),
            ExactRoundClass.Conic or ExactRoundClass.ConicPair or ExactRoundClass.NodalQuartic =>
                CertifyExactCanal(definition, form, first, second),
            _ => throw new NotSupportedException("The exact spine class is unsupported."),
        };
    }

    private static bool CertifyExactCircle(ExactRoundFaceLabel definition, BSplineSurface form,
        RollingBallSupport first, RollingBallSupport second, out AnalyticSurfaceDefinition.Torus? torus)
    {
        torus = null;
        var tolerance = definition.ClassificationTolerance;
        if (definition.NetKind is not (ExactRoundNetKind.Revolution or ExactRoundNetKind.Torus or ExactRoundNetKind.BSpline) ||
            form.RecognizeAnalyticSupport(torusClearance: 0) is not TorusSurface3d own ||
            !TryCreateCircularRound(first, second, definition.ClassificationCenter, Math.PI / 2, out var expected, tolerance))
            return false;

        var orbit = expected.Centerline.Circle;
        var actualAxis = own.Frame.ZAxis;
        var expectedAxis = orbit.Frame.ZAxis;
        var turn = Math.Atan2(actualAxis.Cross(expectedAxis).Length, Math.Abs(actualAxis.Dot(expectedAxis)));
        var distance = turn * (own.MajorRadius + own.MinorRadius) + own.Frame.Origin.OffsetFrom(orbit.Center).Length +
            Math.Abs(own.MajorRadius - orbit.Radius) + Math.Abs(own.MinorRadius - expected.Section.Circle.Radius);
        if (!(distance <= tolerance))
            return false;
        torus = new(orbit.Center, expectedAxis, orbit.Radius, expected.Section.Circle.Radius);
        return true;
    }

    private static RollingBallSupport? ReadRoundContact(ExactRoundContact contact)
    {
        if (ReadRoundSupportSpline(contact.Form) is not { } form || !contact.Parameters.IsFinite)
            return null;

        ISurface3d? support;
        if (contact.Kind == BlendSupportKind.Plane)
        {
            if (!form.IsPlanar())
                return null;
            // The native classifier can use a point on an extended plane, beyond the support's stored trim.
            var bounds = form.ActiveSurfaceBounds;
            var (point, du, dv) = form.EvaluateWithDerivatives(bounds.U.Clamp(contact.Parameters.X), bounds.V.Clamp(contact.Parameters.Y));
            if (!du.TryNormalizeDirection(out var x) || !du.Cross(dv).TryNormalizeDirection(out var normal))
                return null;
            support = new PlanarSurface3d(point, x, normal.Cross(x));
        }
        else
        {
            if (!form.ActiveSurfaceBounds.Contains(contact.Parameters))
                return null;
            support = form.RecognizeAnalyticSupport(torusClearance: 0);
            if (support is null || (contact.Kind, support) is not ((BlendSupportKind.Cylinder, CylinderSurface3d) or
                (BlendSupportKind.Cone, ConeSurface3d) or (BlendSupportKind.Sphere, SphereSurface3d) or
                (BlendSupportKind.Torus, TorusSurface3d)))
                return null;

            var (point, du, dv) = form.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
            if (!du.Cross(dv).TryNormalizeDirection(out var normal) ||
                !TryReadRevolvedSupport(support, out var geometry))
                return null;
            var relative = point.OffsetFrom(geometry.Origin);
            var radial = relative.Subtract(geometry.Axis.Scale(relative.Dot(geometry.Axis)));
            var outward = support switch
            {
                SphereSurface3d => relative,
                TorusSurface3d torus when radial.TryNormalizeDirection(out var direction) => relative.Subtract(direction.Scale(torus.MajorRadius)),
                _ => radial,
            };
            if (normal.Dot(outward) < 0)
                return new(support, -contact.CenterOffset);
        }
        return new(support, contact.CenterOffset);
    }

    internal static BSplineSurface? ReadRoundSupportSpline(ISurface3d support)
    {
        if (support is BSplineSurface cartesian)
            return cartesian;
        if (support is not HomogeneousBSplineSurface { DegreeU: > 0, DegreeV: > 0 } homogeneous)
            return null;

        var controls = new Point3d[homogeneous.ControlPoints.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var (numerator, weight) = homogeneous.ControlPoints[i];
            if (!(weight > 0))
                return null;
            var point = numerator.Divide(weight).AsPoint();
            if (!point.IsFinite)
                return null;
            (controls[i], weights[i]) = (point, weight);
        }
        return BSplineSurface.CreateUnclamped(homogeneous.DegreeU, homogeneous.DegreeV,
            controls, homogeneous.KnotsU, homogeneous.KnotsV, weights);
    }
}
