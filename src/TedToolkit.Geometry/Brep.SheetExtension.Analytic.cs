// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic whole-box and side mappings used by solidcore-ops/src/extend.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static CertifiedSurfaceSidesExtension ContinueCornerFaceSupport(BrepFace face, double distance,
        CancellationToken cancellationToken, CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Tangent)
    {
        var form = face.NurbsForm;
        var domain = form.ActiveSurfaceBounds;
        ISurface3d support = (ISurface3d?)face.ProceduralBlend ?? (ISurface3d?)ReadPlane(face) ?? form;
        if (ReferenceEquals(support, form) && ReadAnalyticFootSupport(face) is { } analytic &&
            ReadSheetAnalyticChart(form, analytic.Surface, analytic.Frame, domain) is { } map)
        {
            support = analytic.Surface;
            domain = map.Domain;
        }
        return support.ExtendBoundariesByCertifiedDistance(domain, distance,
            continuation: continuation, cancellationToken: cancellationToken);
    }

    private static (CertifiedSurfaceBoundaryExtension Result, SheetAnalyticChart? Chart) ContinueSheetSupport(BrepFace face,
        Bounds2d bounds, SurfaceBoundarySides side, double distance, CertifiedSurfaceContinuation continuation)
    {
        if (face.ProceduralBlend is { } blend && blend.Domain == bounds && blend.NurbsForm.ActiveSurfaceBounds == bounds)
            return (blend.ExtendBoundaryByCertifiedDistance(bounds, distance, side, continuation), null);
        if (ReadAnalyticFootSupport(face) is { } analytic)
        {
            var chart = ReadSheetAnalyticChart(face.Surface, analytic.Surface, analytic.Frame, bounds);
            if (chart is not { } map)
                return (new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, bounds, bounds), null);
            var mapped = map.MapSide(side);
            if (continuation == CertifiedSurfaceContinuation.Natural ||
                analytic.Surface is (CylinderSurface3d or ConeSurface3d) && mapped is (SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV))
                return (analytic.Surface.ExtendBoundaryByCertifiedDistance(map.Domain, distance, mapped, continuation), map);
        }
        return (face.Surface.ExtendBoundaryByCertifiedDistance(bounds, distance, side, continuation), null);
    }

    private static SheetAnalyticChart? ReadSheetAnalyticChart(BSplineSurface spline, ISurface3d analytic, Frame3d frame, Bounds2d bounds)
    {
        var middle = bounds.Midpoint;
        var (p, du, dv) = spline.EvaluateWithDerivatives(middle.X, middle.Y);
        var offset = p.OffsetFrom(frame.Origin);
        if (!frame.ZAxis.Cross(offset).TryNormalizeDirection(out var angular) || !du.TryNormalizeDirection(out var u) ||
            !dv.TryNormalizeDirection(out var v))
            return null;
        const double slopeTolerance = 1e-8;
        var swap = Math.Abs(v.Dot(angular)) >= 1 - slopeTolerance && Math.Abs(u.Dot(angular)) <= slopeTolerance;
        if (!swap && !(Math.Abs(u.Dot(angular)) >= 1 - slopeTolerance && Math.Abs(v.Dot(angular)) <= slopeTolerance))
            return null;
        var canonical = swap ? spline.SwapUV() : spline;
        var box = canonical.ActiveSurfaceBounds;
        var azimuth = canonical.CreateIsoCurveAtV(box.Midpoint.Y);
        if (!TryMeasureAngularTraversal(azimuth, frame, out var sweep))
            return null;
        var first = frame.ToLocal(azimuth.Evaluate(azimuth.DomainStart));
        var start = Math.Atan2(first.Y, first.X);
        var end = start + sweep;
        if (Math.Abs(Math.Abs(sweep) - Math.Tau) <= 1e-12)
            end = start + Math.CopySign(Math.Tau, sweep);

        var meridian = canonical.CreateIsoCurveAtU(box.Midpoint.X);
        var from = frame.ToLocal(meridian.Evaluate(meridian.DomainStart));
        var to = frame.ToLocal(meridian.Evaluate(meridian.DomainEnd));
        var vStart = from.Z;
        var vEnd = to.Z;
        if (analytic is SphereSurface3d)
        {
            vStart = Math.Atan2(from.Z, double.Hypot(from.X, from.Y));
            vEnd = Math.Atan2(to.Z, double.Hypot(to.X, to.Y));
        }
        else if (analytic is TorusSurface3d torus)
        {
            var radialWorld = offset.Subtract(frame.ZAxis.Scale(offset.Dot(frame.ZAxis)));
            if (!radialWorld.TryNormalizeDirection(out var radial) ||
                !Frame3d.TryCreate(frame.Origin.Along(radial, torus.MajorRadius), radial, frame.ZAxis, out var meridianFrame) ||
                !TryMeasureAngularTraversal(meridian, meridianFrame, out var tubeSweep))
                return null;
            vStart = Math.Atan2(from.Z, double.Hypot(from.X, from.Y) - torus.MajorRadius) - torus.TubeStartRadians;
            vEnd = vStart + tubeSweep;
        }

        var domain = new Bounds2d(new Point2d(start, vStart), new Point2d(end, vEnd));
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.MaximumLength)))
            return null;
        return new(domain, swap, sweep < 0, vEnd < vStart);
    }

    private readonly record struct SheetAnalyticChart(Bounds2d Domain, bool Swap, bool ReverseU, bool ReverseV)
    {
        internal SurfaceBoundarySides MapSide(SurfaceBoundarySides side)
        {
            var isU = (side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU) != Swap;
            var low = (side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV) != (isU ? ReverseU : ReverseV);
            return (isU, low) switch
            {
                (true, true) => SurfaceBoundarySides.MinimumU,
                (true, false) => SurfaceBoundarySides.MaximumU,
                (false, true) => SurfaceBoundarySides.MinimumV,
                _ => SurfaceBoundarySides.MaximumV,
            };
        }

        internal BSplineSurface RestoreSheetAxes(BSplineSurface surface)
        {
            if (ReverseU)
                surface = surface.ReverseU();
            if (ReverseV)
                surface = surface.ReverseV();
            return Swap ? surface.SwapUV() : surface;
        }
    }
}
