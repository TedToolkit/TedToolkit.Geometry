// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts signed chart placement in ssi/src/trace2d.rs::Emit::point_at.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static bool TryLocateRadialChart(PreparedSplineIntersectionPatch chart, Point3d point, Point2d? hint,
        double modelSize, double maxGap, double domainSlack, out Point2d? parameters, out double margin)
    {
        parameters = null;
        margin = double.NegativeInfinity;
        if (chart.AnalyticForm is not { } form || !AnalyticImplicitSupport.TryRead(chart.AnalyticSupport!, out var support))
            return false;
        var label = form.Label;
        var analog = form.AnalyticChart.Domain;
        var spline = chart.Surface.ActiveSurfaceBounds;
        var preferred = hint is { } seed ? form.ToAnalyticParameters(spline.Clamp(seed)) : analog.Midpoint;
        var (angle, radius, height) = SurfaceProjector.ReadRadialCoordinates(support.Frame, point, preferred.X);
        if (!(double.IsFinite(angle) && double.IsFinite(radius) && double.IsFinite(height)))
            return false;
        const double roundoff = 64 * 2.220446049250313e-16;
        var axis = radius <= roundoff * Math.Max(modelSize, point.OffsetFrom(default).MaximumMagnitude);
        if (axis)
            angle = preferred.X;

        Span<Point2d> candidates = stackalloc Point2d[2];
        var count = 1;
        switch (label)
        {
            case SphereFaceLabel:
                candidates[0] = new(angle, Math.Atan2(height, radius));
                break;
            case TorusFaceLabel torus:
                candidates[0] = new(angle, Math.Atan2(height, radius - torus.MajorRadius) - torus.TubeStartRadians);
                candidates[1] = new(axis ? angle : angle + Math.PI,
                    Math.Atan2(height, -radius - torus.MajorRadius) - torus.TubeStartRadians);
                count = 2;
                break;
            case ConeFaceLabel cone:
                var signedRadius = cone.RadiusAtOrigin + height * Math.Tan(cone.HalfAngleRadians);
                candidates[0] = new(signedRadius < 0 && !axis ? angle + Math.PI : angle, height);
                break;
            default:
                candidates[0] = new(angle, height);
                break;
        }
        var preferredDistance = double.PositiveInfinity;
        for (var i = 0; i < count; i++)
        {
            var uv = candidates[i];
            uv = new(PlaceTurn(uv.X, preferred.X, analog.U, domainSlack),
                label is TorusFaceLabel ? PlaceTurn(uv.Y, preferred.Y, analog.V, domainSlack) : uv.Y);
            var v = label is TorusFaceLabel ring ? uv.Y + ring.TubeStartRadians : uv.Y;
            var p = chart.AnalyticSupport!.Evaluate(uv.X, v);
            if (!(p.OffsetFrom(point).Length <= maxGap))
                continue;
            var candidateMargin = DomainMargin(analog, uv);
            if (candidateMargin < -domainSlack)
            {
                if (parameters is null)
                    margin = Math.Max(margin, candidateMargin);
                continue;
            }
            var pairedUv = spline.Clamp(form.ToSplineParameters(analog.Clamp(uv)));
            if (!(chart.Surface.Evaluate(pairedUv.X, pairedUv.Y).OffsetFrom(point).Length <= maxGap))
                continue;
            var distanceSquared = uv.DistanceSquaredTo(preferred);
            if (parameters is not null && !(distanceSquared < preferredDistance))
                continue;
            (parameters, margin, preferredDistance) = (pairedUv, candidateMargin, distanceSquared);
        }
        return double.IsFinite(margin);

        static double PlaceTurn(double value, double preferred, ParameterInterval range, double slack)
        {
            var near = value + Math.Round((preferred - value) / Math.Tau) * Math.Tau;
            var padding = slack * range.Length;
            return near >= range.Min - padding && near <= range.Max + padding
                ? near
                : value + Math.Round((range.Midpoint - value) / Math.Tau) * Math.Tau;
        }
    }

    private static double DomainMargin(Bounds2d bounds, Point2d uv) =>
        Math.Min(Math.Min(uv.X - bounds.Min.X, bounds.Max.X - uv.X) / bounds.Width,
            Math.Min(uv.Y - bounds.Min.Y, bounds.Max.Y - uv.Y) / bounds.Height);

    private sealed partial class ImplicitPairTracer
    {
        private bool TryPlace(FieldPoint input, Point2d? hint, out SurfaceIntersectionSample? sample, out double margin)
        {
            var domain = _implicit.Surface.ActiveSurfaceBounds;
            if (_implicit.AnalyticSupport is PlanarSurface3d plane)
            {
                sample = null;
                margin = double.NegativeInfinity;
                if (SurfaceProjector.ProjectPlaneDisplacement(plane, input.Point.OffsetFrom(plane.Origin)) is not { IsFinite: true } uv)
                    return false;
                margin = DomainMargin(domain, uv);
                return margin < -DomainSlack || TryLift(input, domain.Clamp(uv), out sample);
            }

            if (TryLocateRadialChart(_implicit, input.Point, hint, _settings.Size, tolerance / 4, DomainSlack,
                out var located, out margin))
            {
                sample = null;
                return located is not { } uv || TryLift(input, uv, out sample);
            }

            sample = null;
            margin = double.NegativeInfinity;
            if (equation.Algebraic is not null && !_implicitBounds.Contains(input.Point, tolerance / 4))
                return true;
            if (!_implicit.TryPlacePoint(input.Point, out var recovered, hint))
                return equation.Algebraic is not null &&
                    _implicit.Surface.GetDistanceLowerBound(input.Point, tolerance / 4) > tolerance / 4;
            margin = DomainMargin(domain, recovered);
            return margin < -DomainSlack || TryLift(input, domain.Clamp(recovered), out sample);
        }

        private bool TryLift(FieldPoint input, Point2d uv, out SurfaceIntersectionSample? sample)
        {
            sample = null;
            var other = _implicit.Surface.Evaluate(uv.X, uv.Y);
            if (!(other.OffsetFrom(input.Point).Length <= tolerance / 4))
                return false;
            var p = input.Point.Along(other.OffsetFrom(input.Point), .5);
            sample = parametricIsFirst ? new(p, input.Parameters, uv) : new(p, uv, input.Parameters);
            return true;
        }

        private Point2d GetImplicitUv(SurfaceIntersectionSample sample) =>
            parametricIsFirst ? sample.SecondParameters : sample.FirstParameters;
    }
}
