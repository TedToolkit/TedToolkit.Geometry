// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/fillet_exact.rs::{classify_blend_spine,pair_plane,touching_point}.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private const double CanalContactRoundoff = 1e-6;

    private static bool CertifyExactCanal(ExactRoundFaceLabel definition, BSplineSurface form,
        RollingBallSupport first, RollingBallSupport second) =>
        TryReadCanalGeometry(definition, first, second, out var canal) &&
        ExactCanalCertificate.LiesOnOffsets(canal.Spine, canal.First, canal.Second) &&
        ExactCanalCertificate.LiesOnCanal(form, canal.Spine, definition.LeaderMap, definition.Radius);

    private static bool TryReadCanalGeometry(ExactRoundFaceLabel definition, RollingBallSupport first,
        RollingBallSupport second, out CanalGeometry canal)
    {
        canal = default;
        if (definition.NetKind != ExactRoundNetKind.BSpline || definition.RadiiCanChange ||
            !TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b))
            return false;
        var tolerance = definition.ClassificationTolerance;
        if (!TryOffsetQuadric(a, first.SignedOffset, tolerance, out var qa, out var contactA) ||
            !TryOffsetQuadric(b, second.SignedOffset, tolerance, out var qb, out var contactB) ||
            ClassifyCanal(qa, qb, contactA, contactB, definition.ClassificationCenter, definition.Radius, tolerance,
                out _, out _) != definition.Class)
            return false;
        var spine = definition.Leader switch
        {
            BSplineCurve spline => spline.ToHomogeneousCurve(),
            HomogeneousBSplineCurve homogeneous => homogeneous,
            _ => null,
        };
        if (spine is null)
            return false;
        canal = new(spine, qa, qb, contactA, contactB);
        return true;
    }

    private readonly record struct CanalGeometry(HomogeneousBSplineCurve Spine, CanalQuadric First, CanalQuadric Second,
        int FirstContact, int SecondContact);

    private static bool TryOffsetQuadric(RevolvedSupport source, double offset, double tolerance, out CanalQuadric quadric, out int contact)
    {
        quadric = default;
        contact = -Math.Sign(offset);
        switch (source.Kind)
        {
            case BlendSupportKind.Plane:
                quadric = new(source.Kind, source.Origin.Along(source.Axis, offset), source.Axis, 0, 0);
                break;
            case BlendSupportKind.Cylinder:
            case BlendSupportKind.Sphere:
                var radius = source.Radius + offset;
                if (!(Math.Abs(radius) > tolerance))
                    return false;
                quadric = new(source.Kind, source.Origin, source.Axis, Math.Abs(radius), 0);
                if (radius < 0)
                    contact = -contact;
                break;
            case BlendSupportKind.Cone:
                var angle = Math.Abs(source.Additional);
                var axis = source.Axis.Scale(Math.Sign(source.Additional));
                var shift = -source.Radius / Math.Tan(angle) - offset / Math.Sin(angle);
                quadric = new(source.Kind, source.Origin.Along(axis, shift), axis, 0, angle);
                break;
            default:
                return false;
        }
        return quadric.Origin.IsFinite && double.IsFinite(quadric.Radius);
    }

    private static ExactRoundClass? ClassifyCanal(CanalQuadric a, CanalQuadric b, int contactA, int contactB,
        Point3d center, double radius, double tolerance, out Plane3d section, out Point3d node)
    {
        section = default;
        node = default;
        var reach = Math.Max(radius, tolerance);
        if (a.Kind != BlendSupportKind.Plane)
            reach = Math.Max(reach, center.OffsetFrom(a.Origin).Length);
        if (b.Kind != BlendSupportKind.Plane)
            reach = Math.Max(reach, center.OffsetFrom(b.Origin).Length);
        var angleTolerance = tolerance / reach;
        if (a.Kind == BlendSupportKind.Plane || b.Kind == BlendSupportKind.Plane)
        {
            var plane = a.Kind == BlendSupportKind.Plane ? a : b;
            var other = a.Kind == BlendSupportKind.Plane ? b : a;
            if (plane.Axis.Cross(other.Axis).Length <= angleTolerance)
                return null;
            var type = other.Kind switch
            {
                BlendSupportKind.Cylinder when Math.Abs(plane.Axis.Dot(other.Axis)) > angleTolerance => (ExactRoundClass?)ExactRoundClass.Conic,
                BlendSupportKind.Cone when Math.Abs(other.Origin.OffsetFrom(plane.Origin).Dot(plane.Axis)) > tolerance => ExactRoundClass.Conic,
                _ => null,
            };
            if (type.HasValue)
                section = new(plane.Origin, plane.Axis);
            return type;
        }

        if (a.IsAxial && b.IsAxial)
        {
            if (a.Axis.Cross(b.Axis).Length <= angleTolerance &&
                (a.Kind == BlendSupportKind.Cylinder && b.Kind == BlendSupportKind.Cylinder ||
                 b.Origin.OffsetFrom(a.Origin).Cross(a.Axis).Length <= tolerance))
                return null;
            if (contactA == contactB && TryMeet(new(a.Origin, a.Axis), new(b.Origin, b.Axis), tolerance, out var intersection))
            {
                var ra = a.InscribedRadius(intersection);
                var rb = b.InscribedRadius(intersection);
                if (ra > tolerance && Math.Abs(ra - rb) <= tolerance &&
                    TryReadPairPlane(a, b, intersection, ra + (rb - ra) * .5, center, tolerance, out section))
                    return ExactRoundClass.ConicPair;
            }
        }
        else
        {
            if (a.Kind == b.Kind)
                return null;
            var axial = a.IsAxial ? a : b;
            var sphere = a.IsAxial ? b : a;
            if (sphere.Origin.OffsetFrom(axial.Origin).Cross(axial.Axis).Length <= tolerance)
                return null;
        }

        return TryReadNodalContact(a, b, contactA, contactB, tolerance, out node) ? ExactRoundClass.NodalQuartic : null;
    }

    private static bool TryReadPairPlane(CanalQuadric a, CanalQuadric b, Point3d axes, double radius, Point3d center,
        double tolerance, out Plane3d plane)
    {
        var na = a.Axis.Divide(Math.Cos(a.Angle));
        var nb = b.Axis.Divide(Math.Cos(b.Angle));
        var pa = radius * Math.Tan(a.Angle);
        var pb = radius * Math.Tan(b.Angle);
        var near = center.OffsetFrom(axes);
        var first = Candidate(1, out var firstPlane);
        var second = Candidate(-1, out var secondPlane);
        plane = first <= second ? firstPlane : secondPlane;
        return Math.Min(first, second) <= tolerance;

        double Candidate(int sign, out Plane3d candidate)
        {
            var normal = na.Scale(sign).Subtract(nb);
            var length = normal.Length;
            var signed = pb - sign * pa;
            if (!(length > CanalContactRoundoff))
            {
                candidate = default;
                return double.PositiveInfinity;
            }
            var unit = normal.Divide(length);
            candidate = new(axes.Along(unit, signed / length), unit);
            return Math.Abs(near.Dot(unit) - signed / length);
        }
    }

    private static bool TryReadNodalContact(CanalQuadric a, CanalQuadric b, int contactA, int contactB, double tolerance, out Point3d node)
    {
        node = default;
        Span<Vector3d> directions = stackalloc Vector3d[2];
        var dotA = -contactA * Math.Sin(a.Angle);
        var dotB = -contactB * Math.Sin(b.Angle);
        if (a.IsAxial && b.IsAxial)
        {
            var cosine = a.Axis.Dot(b.Axis);
            var det = 1 - cosine * cosine;
            if (det <= CanalContactRoundoff)
                return false;
            var inside = a.Axis.Scale((dotA - cosine * dotB) / det).Add(b.Axis.Scale((dotB - cosine * dotA) / det));
            var square = 1 - inside.LengthSquared;
            if (square < 0)
                return false;
            var shift = a.Axis.Cross(b.Axis).Scale(Math.Sqrt(square / det));
            directions[0] = inside.Add(shift);
            directions[1] = inside.Subtract(shift);
        }
        else
        {
            var axial = a.IsAxial ? a : b;
            var sphere = a.IsAxial ? b : a;
            var cosine = a.IsAxial ? dotA : dotB;
            var displacement = sphere.Origin.OffsetFrom(axial.Origin);
            if (!displacement.Subtract(axial.Axis.Scale(displacement.Dot(axial.Axis))).TryNormalizeDirection(out var across))
                return false;
            var radial = across.Scale(Math.Sqrt(Math.Max(0, 1 - cosine * cosine)));
            directions[0] = axial.Axis.Scale(cosine).Add(radial);
            directions[1] = axial.Axis.Scale(cosine).Subtract(radial);
        }

        foreach (var direction in directions)
        {
            if (!direction.TryNormalizeDirection(out var normal) ||
                !a.TryContactLocus(normal.Scale(contactA), out var first) || !b.TryContactLocus(normal.Scale(contactB), out var second))
                continue;
            Point3d candidate;
            if (a.IsAxial && b.IsAxial)
            {
                if (!TryMeet(first, second, tolerance, out candidate))
                    continue;
            }
            else
            {
                var line = a.IsAxial ? first : second;
                candidate = a.IsAxial ? second.Origin : first.Origin;
                if (candidate.OffsetFrom(line.Origin).Cross(line.Direction).Length > tolerance)
                    continue;
            }
            if (a.HasContact(candidate, normal, contactA, tolerance) && b.HasContact(candidate, normal, contactB, tolerance))
            {
                node = candidate;
                return true;
            }
        }
        return false;
    }

    private static bool TryMeet(Line3d first, Line3d second, double tolerance, out Point3d point)
    {
        point = default;
        if (first.Direction.Cross(second.Direction).LengthSquared <= CanalContactRoundoff ||
            !first.TryGetClosestParameters(second, out var parameters))
            return false;
        var p = first.Evaluate(parameters.FirstParameter);
        var q = second.Evaluate(parameters.SecondParameter);
        point = p.Midpoint(q);
        return p.OffsetFrom(q).Length <= tolerance;
    }
}

internal readonly record struct CanalQuadric(BlendSupportKind Kind, Point3d Origin, Vector3d Axis, double Radius, double Angle)
{
    internal bool IsAxial => Kind is BlendSupportKind.Cylinder or BlendSupportKind.Cone;

    internal Vector3d ApplyQuadratic(Vector3d vector)
    {
        var cosine = Math.Cos(Angle);
        return vector.Scale(cosine * cosine).Subtract(Axis.Scale(vector.Dot(Axis)));
    }

    internal double InscribedRadius(Point3d axisPoint) => Kind == BlendSupportKind.Cylinder
        ? Radius : axisPoint.OffsetFrom(Origin).Dot(Axis) * Math.Sin(Angle);

    internal bool TryContactLocus(Vector3d normal, out Line3d locus)
    {
        locus = default;
        if (Kind == BlendSupportKind.Sphere)
        {
            locus = new(Origin.Along(normal, Radius), default);
            return true;
        }
        var sine = Math.Sin(Angle);
        var axial = normal.Dot(Axis);
        if (Math.Abs(axial + sine) > 1e-6)
            return false;
        if (Kind == BlendSupportKind.Cylinder)
        {
            locus = new(Origin.Along(normal, Radius), Axis);
            return true;
        }
        if (!Axis.Subtract(normal.Scale(axial)).TryNormalizeDirection(out var tangent))
            return false;
        locus = new(Origin, tangent);
        return true;
    }

    internal bool HasContact(Point3d point, Vector3d normal, int contact, double tolerance)
    {
        var displacement = point.OffsetFrom(Origin);
        var height = displacement.Dot(Axis);
        if (Kind == BlendSupportKind.Cone && height <= tolerance)
            return false;
        var across = displacement.Subtract(Axis.Scale(height));
        var (sine, cosine) = Math.SinCos(Angle);
        if (!across.TryNormalizeDirection(out var radial))
            return false;
        var distance = (across.Length - Radius) * cosine - height * sine;
        var direction = radial.Scale(cosine).Subtract(Axis.Scale(sine));
        return Math.Abs(distance) <= tolerance && direction.Dot(normal) * contact >= 1 - 1e-6;
    }
}
