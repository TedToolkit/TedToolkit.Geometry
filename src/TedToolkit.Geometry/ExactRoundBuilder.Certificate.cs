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
            !TryCreateCircularRound(first, second, definition.ClassificationCenter, Math.PI / 2, out var expected, tolerance) &&
            !TryRecoverConePairCircle(definition, first, second, out expected) &&
            !TryRecoverPlaneCylinderCircle(definition, first, second, out expected))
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

    private static bool TryRecoverPlaneCylinderCircle(ExactRoundFaceLabel definition, RollingBallSupport first,
        RollingBallSupport second, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out CircularRoundPatch? patch)
    {
        patch = null;
        var planeFirst = first.Surface is PlanarSurface3d;
        var cylinderSupport = planeFirst ? second : first;
        if ((planeFirst ? first : second).Surface is not PlanarSurface3d plane ||
            cylinderSupport.Surface is not CylinderSurface3d cylinder ||
            !TryReadPlaneNormal(plane, out var normal) ||
            normal.Cross(cylinder.Frame.ZAxis).Length > CertifiedGeometry.Gamma(1024))
            return false;

        // Independently recovered axes can separate after a rigid placement. Require the
        // entire original cylinder net to satisfy the cylinder aligned to the cap plane.
        var contact = planeFirst ? definition.Second : definition.First;
        var axis = normal.Scale(Math.Sign(normal.Dot(cylinder.Frame.ZAxis)));
        if (!Frame3d.TryCreateFromStep(cylinder.Frame.Origin, axis, cylinder.Frame.XAxis, out var frame) ||
            ReadRoundSupportSpline(contact.Form) is not { } form)
            return false;
        var aligned = new CylinderSurface3d(frame, cylinder.Radius);
        if (!form.LiesOnAnalyticSupport(aligned))
            return false;
        var recovered = cylinderSupport with { Surface = aligned };
        return TryCreateCircularRound(planeFirst ? first : recovered, planeFirst ? recovered : second,
            definition.ClassificationCenter, Math.PI / 2, out patch, definition.ClassificationTolerance);
    }

    private static bool TryRecoverConePairCircle(ExactRoundFaceLabel definition, RollingBallSupport first,
        RollingBallSupport second, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out CircularRoundPatch? patch)
    {
        patch = null;
        if (first.Surface is not ConeSurface3d a || second.Surface is not ConeSurface3d b)
            return false;
        // Narrow sectors can give independently recovered axes that disagree at roundoff.
        // Use a support's own axis and the original contact to recover each radius. Each
        // new cone must satisfy the implicit Bernstein test on every span of its original net.
        var frame = a.Frame;
        return Recover(a, first, definition.First, out var one) && Recover(b, second, definition.Second, out var two) &&
            TryCreateCircularRound(one, two, definition.ClassificationCenter, Math.PI / 2, out patch, definition.ClassificationTolerance);

        bool Recover(ConeSurface3d source, RollingBallSupport support, ExactRoundContact contact, out RollingBallSupport recovered)
        {
            recovered = default;
            var axis = frame.ZAxis;
            var alignment = axis.Dot(source.Frame.ZAxis);
            if (axis.Cross(source.Frame.ZAxis).Length > CertifiedGeometry.Gamma(1024) ||
                ReadRoundSupportSpline(contact.Form) is not { } form)
                return false;
            var origin = frame.Origin.Along(axis, source.Frame.Origin.OffsetFrom(frame.Origin).Dot(axis));
            if (!Frame3d.TryCreateFromStep(origin, axis.Scale(Math.Sign(alignment)), frame.XAxis, out var coaxial))
                return false;
            var (point, du, dv) = form.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
            if (!du.Cross(dv).TryNormalizeDirection(out var normal) ||
                point.Along(normal, contact.CenterOffset).OffsetFrom(definition.ClassificationCenter).Length > definition.ClassificationTolerance)
                return false;
            var delta = point.OffsetFrom(origin);
            var z = delta.Dot(coaxial.ZAxis);
            var radius = delta.Subtract(coaxial.ZAxis.Scale(z)).Length - z * source.Slope;
            if (!(radius > 0 && double.IsFinite(radius)))
                return false;
            var cone = new ConeSurface3d(coaxial, radius, source.HalfAngleRadians);
            if (!form.LiesOnAnalyticSupport(cone))
                return false;
            recovered = new(cone, support.SignedOffset);
            return true;
        }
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
            if (contact.Kind == BlendSupportKind.Cone && support is CylinderSurface3d)
                support = form.RecognizeNativeZeroTaperCone();
            if (support is null || (contact.Kind, support) is not ((BlendSupportKind.Cylinder, CylinderSurface3d) or
                (BlendSupportKind.Cone, ConeSurface3d or CylinderSurface3d) or
                (BlendSupportKind.Sphere, SphereSurface3d) or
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
