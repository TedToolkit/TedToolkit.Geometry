// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts chart-preserving support offsets in surface/procedural_blend/offset.rs.

namespace TedToolkit.Geometry;

internal static class RoundOffsetSupports
{
    internal static void Validate(double distance, double tolerance)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    internal static bool TryMove(ISurface3d support, double distance, double tolerance, out ISurface3d? moved)
    {
        moved = null;
        if (distance == 0)
        {
            moved = support;
            return true;
        }
        switch (support)
        {
            case PlanarSurface3d plane:
                moved = new PlanarSurface3d(plane.Origin.Along(plane.Normal, distance), plane.AxisU, plane.AxisV);
                return true;
            case CylinderSurface3d cylinder:
                if (cylinder.Radius + distance > tolerance)
                    moved = new CylinderSurface3d(cylinder.Frame, cylinder.Radius + distance);
                return true;
            case SphereSurface3d sphere:
                if (sphere.Radius + distance > tolerance)
                    moved = new SphereSurface3d(sphere.Frame, sphere.Radius + distance);
                return true;
            case ConeSurface3d cone:
            {
                var (sine, cosine) = Math.SinCos(cone.HalfAngleRadians);
                var radius = cone.RadiusAtOrigin + distance * cosine;
                if (!(radius > tolerance))
                    return false;
                moved = new ConeSurface3d(cone.Frame.Translate(cone.Frame.ZAxis.Scale(-distance * sine)), radius, cone.HalfAngleRadians);
                return true;
            }
            case TorusSurface3d torus:
            {
                var tube = torus.MinorRadius + distance;
                if (tube >= torus.MajorRadius)
                    return false;
                if (tube > tolerance)
                    moved = new TorusSurface3d(torus.Frame, torus.MajorRadius, tube, torus.TubeStartRadians);
                return true;
            }
            case BSplineSurface or HomogeneousBSplineSurface:
                if (ExactRoundBuilder.ReadRoundSupportSpline(support) is not { } spline)
                    return false;
                var success = TryMoveSpline(spline, distance, tolerance, out var form);
                moved = form;
                return success;
            default:
                return false;
        }
    }

    internal static bool TryMoveSpline(BSplineSurface source, double distance, double tolerance, out BSplineSurface? moved)
    {
        moved = null;
        var uv = source.ActiveSurfaceBounds.Midpoint;
        var (point, du, dv) = source.EvaluateWithDerivatives(uv.X, uv.Y);
        if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal))
            return false;
        if (source.IsPlanar())
        {
            moved = source.Transform(Transform3d.Identity.Translate(normal.Scale(distance)));
            return true;
        }
        switch (source.RecognizeAnalyticSupport(torusClearance: 0))
        {
            case CylinderSurface3d cylinder:
            {
                var radius = cylinder.Radius + OrientedDistance(cylinder.Frame, 0);
                if (radius > tolerance)
                    moved = source.Transform(Brep.CreateRadialScale(cylinder.Frame, radius / cylinder.Radius));
                return true;
            }
            case SphereSurface3d sphere:
            {
                var radius = sphere.Radius + Math.CopySign(1, normal.Dot(point.OffsetFrom(sphere.Frame.Origin))) * distance;
                if (radius > tolerance)
                {
                    var ratio = radius / sphere.Radius;
                    moved = source.Transform(Transform3d.Identity.Scale(new(ratio, ratio, ratio), sphere.Frame.Origin));
                }
                return true;
            }
            case ConeSurface3d cone:
            {
                var signed = OrientedDistance(cone.Frame, 0);
                var (sine, cosine) = Math.SinCos(cone.HalfAngleRadians);
                var (form, clipped) = Brep.OffsetConeForm(source, cone, -signed * sine, signed * cosine);
                if (clipped != SurfaceBoundarySides.None)
                    return false;
                moved = form;
                return true;
            }
            case TorusSurface3d torus:
            {
                var radius = torus.MinorRadius + OrientedDistance(torus.Frame, torus.MajorRadius);
                if (radius <= tolerance)
                    return true;
                var form = Brep.OffsetToroidalForm(source, torus, radius, hasSeam: false, rectangularBoundary: true, out var clipped);
                if (clipped != SurfaceBoundarySides.None)
                    return false;
                moved = form;
                return true;
            }
            default:
                return false;
        }

        double OrientedDistance(Frame3d frame, double majorRadius)
        {
            var fromAxis = point.OffsetFrom(frame.Origin);
            var radial = fromAxis.Subtract(frame.ZAxis.Scale(fromAxis.Dot(frame.ZAxis)));
            var outward = majorRadius > 0 && radial.TryNormalizeDirection(out var direction)
                ? fromAxis.Subtract(direction.Scale(majorRadius)) : radial;
            return Math.CopySign(1, normal.Dot(outward)) * distance;
        }
    }
}
