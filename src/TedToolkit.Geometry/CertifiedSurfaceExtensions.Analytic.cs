// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/continued.rs, surface/cone/continued.rs and the analytic length in surface/extend/analytic.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private const double ParameterRoundoff = 4.440892098500626e-16;
    private const double RelativeAnalyticLengthStop = 1e-9;
    private const double RelativeAnalyticRoundingLimit = 1e-6;

    private static CertifiedSurfaceBoundaryExtension ExtendAnalytic(ISurface3d surface, Bounds2d domain, Bounds2d measure,
        SurfaceBoundarySides side, bool alongU, bool atStart, CertifiedSurfaceContinuation mode, double distance)
    {
        var row = alongU ? domain.U : domain.V;
        var end = atStart ? row.Min : row.Max;
        var limit = GetAnalyticLimit(surface, alongU);
        ValidateAnalyticDomain(surface, domain);
        var straight = surface is PlanarSurface3d || !alongU && surface is (ConeSurface3d or CylinderSurface3d);
        if (mode != CertifiedSurfaceContinuation.Natural && !straight)
            return ExtendAsSpline(surface, domain, measure, side, alongU, atStart, mode, distance);

        if (GetAnalyticScale(surface, alongU, domain.Midpoint.Y) is not { } speed)
            return Refused(CertifiedSurfaceExtensionStatus.UnsupportedSurface);
        if (!speed.IsFinite)
            return Refused(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        if (!(speed.Low > 0))
            return Refused(CertifiedSurfaceExtensionStatus.DegenerateSide);

        var delta = distance / double.Lerp(speed.Low, speed.High, .5);
        var target = atStart ? end - delta : end + delta;
        if (limit is AnalyticLimit.Turn or AnalyticLimit.Pole)
        {
            var (status, boundary) = limit == AnalyticLimit.Pole
                ? (CertifiedSurfaceExtensionStatus.PastPole, atStart ? -Math.PI / 2 : Math.PI / 2)
                : (CertifiedSurfaceExtensionStatus.OverOneTurn, atStart ? row.Max - Math.Tau : row.Min + Math.Tau);
            var slack = ParameterRoundoff * Math.Max(Math.Abs(boundary), Math.Max(Math.Abs(end),
                limit == AnalyticLimit.Pole ? Math.PI / 2 : Math.Tau));
            if ((atStart ? boundary - target : target - boundary) > slack || boundary == end)
                return Refused(status, LimitDistance(boundary));
            target = atStart ? Math.Max(boundary, target) : Math.Min(boundary, target);
        }
        if (!double.IsFinite(target))
            return Refused(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        if (target == end)
            return new(CertifiedSurfaceExtensionStatus.BelowParameterResolution, surface, domain, domain);

        if (limit == AnalyticLimit.Apex && surface is ConeSurface3d cone)
        {
            var retained = atStart ? row.Max : row.Min;
            if (!HasPositiveConeRadius(cone, retained))
                return Refused(CertifiedSurfaceExtensionStatus.PastApex);
            var radius = ConeRadius(cone, target);
            if (!(radius.Low > ApexRoundoff(cone, target)))
            {
                var remainingRadius = ConeRadius(cone, end).TightSubtract(2 * ApexRoundoff(cone, end));
                var remainingLength = (remainingRadius / Math.Abs(cone.Slope) * speed).Low;
                return Refused(CertifiedSurfaceExtensionStatus.PastApex, remainingLength > 0 ? remainingLength : null);
            }
        }

        var length = Measure(target);
        var rounding = length.TightSubtract(length.Low).High;
        var allowance = Math.Max(distance * RelativeAnalyticLengthStop, rounding);
        if (!length.IsFinite || rounding > distance * RelativeAnalyticRoundingLimit ||
            length.Low < distance - allowance || length.High > distance + allowance)
            return Refused(CertifiedSurfaceExtensionStatus.DistanceNotCertified);

        return new(CertifiedSurfaceExtensionStatus.Extended, surface, WidenDomain(domain, alongU, atStart, target), domain,
            new SurfaceSideLength(length.Low, length.High, 0, rounding, true, 0));

        CertifiedSurfaceBoundaryExtension Refused(CertifiedSurfaceExtensionStatus status, double? available = null) =>
            new(status, null, domain, domain, WorkableDistance: available);

        double LimitDistance(double boundary) => Math.Max(0, Measure(boundary).Low);

        Interval Measure(double boundary) => (atStart ? ((Interval)end).TightSubtract(boundary) :
            ((Interval)boundary).TightSubtract(end)).TightMultiply(speed);
    }

    private static CertifiedSurfaceBoundaryExtension ExtendAsSpline(ISurface3d surface, Bounds2d domain,
        Bounds2d measure, SurfaceBoundarySides side, bool alongU, bool atStart, CertifiedSurfaceContinuation mode,
        double distance)
    {
        var label = GetAnalyticSplineLabel(surface);
        if (label is null)
            return new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, domain, domain);
        var form = SurfaceSplineForm.CreateOnOwnArcs(label, domain);
        var active = ReadSplineDomain(form.Spline);
        var modeled = form.ModeledDomain;
        if (SideCoordinate(modeled, alongU, atStart) != SideCoordinate(active, alongU, atStart))
            return new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, domain, domain);

        var measured = measure == domain ? modeled : new Bounds2d(form.ToSplineParameters(measure.Min),
            form.ToSplineParameters(measure.Max));
        var result = ExtendSpline(form.Spline, modeled, measured, side, alongU, atStart, mode, distance, form);
        return result.Status == CertifiedSurfaceExtensionStatus.Extended ? result :
            new(result.Status, null, domain, domain, WorkableDistance: result.WorkableDistance);
    }

    internal static IBrepFaceLabel? GetAnalyticSplineLabel(ISurface3d surface) => surface switch
    {
        CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
        ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
        SphereSurface3d sphere => new SphereFaceLabel(sphere.Frame, sphere.Radius),
        TorusSurface3d torus => new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
        ToroidalSurface3d { MajorRadius: > 0 } torus => new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, 0),
        _ => null,
    };

    private static AnalyticLimit GetAnalyticLimit(ISurface3d surface, bool alongU) => surface switch
    {
        CylinderSurface3d => alongU ? AnalyticLimit.Turn : AnalyticLimit.Open,
        ConeSurface3d => alongU ? AnalyticLimit.Turn : AnalyticLimit.Apex,
        SphereSurface3d => alongU ? AnalyticLimit.Turn : AnalyticLimit.Pole,
        TorusSurface3d or ToroidalSurface3d => AnalyticLimit.Turn,
        _ => AnalyticLimit.Open,
    };

    private static void ValidateAnalyticDomain(ISurface3d surface, Bounds2d domain)
    {
        if (GetAnalyticLimit(surface, alongU: true) == AnalyticLimit.Turn && ExceedsTurn(domain.U) ||
            GetAnalyticLimit(surface, alongU: false) == AnalyticLimit.Turn && ExceedsTurn(domain.V) ||
            surface is SphereSurface3d && (domain.Min.Y < -Math.PI / 2 || domain.Max.Y > Math.PI / 2) ||
            surface is ConeSurface3d cone && (ConeRadius(cone, domain.Min.Y).High < 0 || ConeRadius(cone, domain.Max.Y).High < 0))
            throw new ArgumentOutOfRangeException(nameof(domain), "The rectangle exceeds the analytic support limits.");

        static bool ExceedsTurn(ParameterInterval interval) =>
            interval.Length - Math.Tau > ParameterRoundoff * Math.Max(Math.Tau, interval.MaximumMagnitude);
    }

    private static Interval? GetAnalyticScale(ISurface3d surface, bool alongU, double height) => surface switch
    {
        PlanarSurface3d plane => new RoundedVector3d(alongU ? plane.AxisU : plane.AxisV).Length(),
        CylinderSurface3d cylinder => alongU ? cylinder.Radius : 1,
        ConeSurface3d cone => alongU ? ConeRadius(cone, height) : new RoundedVector3d(new Vector3d(1, cone.Slope, 0)).Length(),
        SphereSurface3d sphere => alongU ? RadialRate(0, sphere.Radius, height) : sphere.Radius,
        TorusSurface3d torus => alongU ? RadialRate(torus.MajorRadius, torus.MinorRadius,
            ((Interval)height).TightAdd(torus.TubeStartRadians)) : torus.MinorRadius,
        ToroidalSurface3d torus => alongU ? RadialRate(torus.MajorRadius, torus.MinorRadius, height) : torus.MinorRadius,
        _ => null,
    };

    private static Interval RadialRate(double major, double minor, Interval angle)
    {
        if (!CertifiedCurveSegments.TrySinCos(angle, out var trig))
            return new(double.NegativeInfinity, double.PositiveInfinity);
        var radius = (trig.Cos.TightMultiply(minor)).TightAdd(major);
        if (radius.High < 0)
            return new(-radius.High, -radius.Low);
        return new(Math.Max(0, radius.Low), radius.Magnitude);
    }

    private static Interval ConeRadius(ConeSurface3d cone, double height) =>
        ((Interval)cone.Slope).TightMultiply(height).TightAdd(cone.RadiusAtOrigin);

    private static bool HasPositiveConeRadius(ConeSurface3d cone, double height) =>
        ConeRadius(cone, height).Low > ApexRoundoff(cone, height);

    private static double ApexRoundoff(ConeSurface3d cone, double height) =>
        ParameterRoundoff * (cone.RadiusAtOrigin + Math.Abs(cone.Slope * height) +
            (1 + cone.Slope * cone.Slope) * Math.Abs(cone.HalfAngleRadians * height));

    private enum AnalyticLimit
    {
        Open,
        Turn,
        Pole,
        Apex,
    }
}
