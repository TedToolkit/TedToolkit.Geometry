// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fold_certificate::certify_no_fold and its analytic and swept dispatch.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The outcome of certifying a surface continuation.</summary>
public enum SurfaceFoldStatus
{
    /// <summary>The surface kind or generator has no supported continuation certificate.</summary>
    Unsupported,
    /// <summary>The continuation passed the local normal checks.</summary>
    Proved,
    /// <summary>A rectangle is nonfinite, unordered, or has zero area.</summary>
    InvalidDomain,
    /// <summary>The spline's degrees or end spans cannot be certified.</summary>
    SplineForm,
    /// <summary>A rational weight is not proved positive throughout the continuation.</summary>
    WeightNotPositive,
    /// <summary>The normal cannot be proved to stay nonzero on a continued piece.</summary>
    NormalNotProved,
    /// <summary>A reversal across an original side cannot be excluded.</summary>
    TurnBackAcrossSide,
    /// <summary>A reversal across a knot with at most position continuity cannot be excluded.</summary>
    TurnBackAcrossKnot,
    /// <summary>The analytic normal changes sign in the candidate rectangle.</summary>
    AnalyticTurnsBack,
    /// <summary>The analytic normal may vanish outside the original domain.</summary>
    AnalyticVanishes,
    /// <summary>The certificate exceeded the available arithmetic precision or work budget.</summary>
    LimitReached,
}

/// <summary>A local continuation certificate with an optional witness in the surface parameter chart.</summary>
/// <param name="Status">The certificate outcome.</param>
/// <param name="Parameters">The center or analytic location of an unresolved region, when available.</param>
public readonly record struct SurfaceFoldCertificate(SurfaceFoldStatus Status, Point2d? Parameters = null)
{
    /// <summary>Whether the continuation passed the local normal checks.</summary>
    public bool IsProved => Status == SurfaceFoldStatus.Proved;
}

/// <summary>Certifies the local orientation of a surface continued outside its modeled rectangle.</summary>
public static class SurfaceContinuationValidation
{
    private static readonly Interval Pi = Interval.Outward(Math.PI, Math.PI);

    /// <summary>Checks normal degeneration and reversals in a proposed continuation.</summary>
    /// <param name="surface">The original surface definition.</param>
    /// <param name="naturalDomain">The original modeled rectangle, in the surface's public coordinate units.</param>
    /// <param name="domain">The finite rectangle to certify, using radians on analytic angular axes.</param>
    /// <param name="cancellationToken">Cancels control-net construction and subdivision.</param>
    /// <returns>The certificate or the location and reason the proof stopped.</returns>
    /// <remarks>Spline end spans continue as polynomials or rational functions. Existing boundary poles may be
    /// retained. In the final band of subdivisions adjacent to an original side, the normal test allows
    /// coefficients whose sign is undecided by rounding. The certificate checks local orientation.
    /// Distant overlaps, including repeated turns of a cylinder, require a separate intersection check.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public static SurfaceFoldCertificate CertifyNoFold(ISurface3d surface, Bounds2d naturalDomain, Bounds2d domain,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        cancellationToken.ThrowIfCancellationRequested();
        if (!Valid(naturalDomain) || !Valid(domain))
            return new(SurfaceFoldStatus.InvalidDomain);

        return surface switch
        {
            PlanarSurface3d plane => new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV)).ScaledLength().Low > 0
                ? Proved : new(SurfaceFoldStatus.NormalNotProved, domain.Midpoint),
            CylinderSurface3d => Proved,
            ConeSurface3d cone => CertifyAnalytic(cone.RadiusAtOrigin, cone.Slope, null, naturalDomain, domain),
            SphereSurface3d => CertifyAnalytic(0, 1, 0, naturalDomain, domain),
            TorusSurface3d torus => CertifyAnalytic(torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians, naturalDomain, domain),
            ToroidalSurface3d torus => CertifyAnalytic(torus.MajorRadius, torus.MinorRadius, 0, naturalDomain, domain),
            BSplineSurface spline => spline.CertifyEndSpanFolds(naturalDomain, domain, cancellationToken),
            BallPatchSurface3d ball => ball.Spline.CertifyEndSpanFolds(naturalDomain, domain, cancellationToken),
            LinearExtrusionSurface3d extrusion => CertifyExtrusion(extrusion, naturalDomain, domain, cancellationToken),
            PlacedRevolutionSurface3d revolution => CertifyRevolution(revolution, naturalDomain, domain),
            _ => new(SurfaceFoldStatus.Unsupported, domain.Midpoint),
        };
    }

    internal static SurfaceFoldCertificate Proved => new(SurfaceFoldStatus.Proved);

    private static bool Valid(Bounds2d bounds) =>
        bounds.Width > 0 && double.IsFinite(bounds.Width) && bounds.Height > 0 && double.IsFinite(bounds.Height);

    private static SurfaceFoldCertificate CertifyAnalytic(double baseline, double coefficient, double? phase,
        Bounds2d natural, Bounds2d domain)
    {
        var range = domain.V;
        var sign = 0;
        var result = CheckEnd(range.Min) ?? CheckEnd(range.Max);
        if (result is not null)
            return result.Value;
        if (phase is { } offset)
        {
            var shift = ((Interval)range.Min).TightAdd(offset).Hull(((Interval)range.Max).TightAdd(offset));
            var quotient = shift.TightDivide(Pi);
            var first = Math.Ceiling(quotient.Low);
            var last = Math.Floor(quotient.High);
            if (!quotient.IsFinite || last - first > 64 || first < -int.MaxValue || last > int.MaxValue)
                return new(SurfaceFoldStatus.LimitReached, domain.Midpoint);
            for (var k = (long)first; k <= (long)last; k++)
            {
                var v = Math.Clamp(k * Math.PI - offset, range.Min, range.Max);
                var value = ((Interval)coefficient).TightMultiply((k & 1) == 0 ? 1 : -1).TightAdd(baseline);
                if (Check(v, value) is { } failure)
                    return failure;
            }
        }
        return sign != 0 ? Proved : new(SurfaceFoldStatus.NormalNotProved, domain.Midpoint);

        SurfaceFoldCertificate? CheckEnd(double v)
        {
            if (phase is not { } angle)
            {
                // fold_certificate.rs::analytic::certify bounds the cone's stored-angle
                // radius formula as a whole, including the slope computed from the angle.
                // Even an exact subtraction of the rounded terms can leave a tiny residual.
                var radius = baseline + coefficient * v;
                var error = CertifiedGeometry.Gamma(16) * (Math.Abs(baseline) + Math.Abs(radius - baseline));
                return Check(v, radius, error);
            }
            if (!CertifiedCurveSegments.TrySinCos(((Interval)v).TightAdd(angle), out var trig))
                return new(SurfaceFoldStatus.LimitReached, new(domain.Midpoint.X, v));
            return Check(v, trig.Cos.TightMultiply(coefficient).TightAdd(baseline));
        }

        SurfaceFoldCertificate? Check(double v, Interval value, double error = 0)
        {
            var parameters = new Point2d(domain.Midpoint.X, v);
            if (!value.IsFinite || !double.IsFinite(error))
                return new(SurfaceFoldStatus.LimitReached, parameters);
            var current = value.Low > error ? 1 : value.High < -error ? -1 : 0;
            if (current == 0)
                return natural.V.Contains(v) ? null : new(SurfaceFoldStatus.AnalyticVanishes, parameters);
            if (sign != 0 && sign != current)
                return new(SurfaceFoldStatus.AnalyticTurnsBack, parameters);
            sign = current;
            return null;
        }
    }

    private static SurfaceFoldCertificate CertifyExtrusion(LinearExtrusionSurface3d extrusion, Bounds2d natural,
        Bounds2d domain, CancellationToken cancellationToken)
    {
        if (domain.U.IsContainedBy(natural.U))
            return Proved;
        if (extrusion.Profile is BSplineCurve spline)
            return BSplineSurface.CertifyExtrudedEndSpans(spline, extrusion.TranslationPerUnit, natural, domain, cancellationToken);
        if (!TryReadLine(extrusion.Profile, out _, out var tangent))
            return new(SurfaceFoldStatus.Unsupported, domain.Midpoint);
        var normal = tangent.Cross(new(extrusion.TranslationPerUnit));
        return normal.ScaledLength().Low > 0 ? Proved : new(SurfaceFoldStatus.NormalNotProved, domain.Midpoint);
    }

    private static SurfaceFoldCertificate CertifyRevolution(PlacedRevolutionSurface3d surface, Bounds2d natural, Bounds2d domain)
    {
        var source = surface.ProfileParameterFirst ? natural.U : natural.V;
        var target = surface.ProfileParameterFirst ? domain.U : domain.V;
        var placement = surface.Placement;
        var determinant = new RoundedVector3d(placement.XAxis)
            .Dot(new RoundedVector3d(placement.YAxis).Cross(new(placement.ZAxis)));
        if (!determinant.IsFinite || (determinant.Low <= 0 && determinant.High >= 0))
            return new(SurfaceFoldStatus.NormalNotProved, domain.Midpoint);
        if (target.IsContainedBy(source))
            return Proved;
        if (!TryReadLine(surface.Profile, out var start, out var tangent) ||
            !surface.AxisDirection.TryNormalizeDirection(out var axis))
            return new(SurfaceFoldStatus.Unsupported, domain.Midpoint);
        var origin = start - new RoundedVector3d(surface.AxisOrigin);
        var middle = MeridianNormal(source.Evaluate(.5));
        if (!TryReadDirection(middle, out var direction))
            return new(SurfaceFoldStatus.NormalNotProved, domain.Midpoint);
        foreach (var t in new[] { target.Min, source.Min, source.Max, target.Max })
        {
            if (!target.Contains(t))
                continue;
            var value = MeridianNormal(t).Dot(new(direction));
            if (!value.IsFinite || !(value.Low > 0 || source.Contains(t) && value.High >= 0))
                return new(SurfaceFoldStatus.NormalNotProved,
                    surface.ProfileParameterFirst ? new(t, domain.Midpoint.Y) : new(domain.Midpoint.X, t));
        }
        return Proved;

        RoundedVector3d MeridianNormal(double t) => new RoundedVector3d(axis).Cross(origin + tangent * t).Cross(tangent);
    }

    internal static bool TryReadDirection(RoundedVector3d vector, out Vector3d direction)
    {
        direction = default;
        if (!vector.IsFinite)
            return false;
        return new Vector3d(double.Lerp(vector.X.Low, vector.X.High, .5), double.Lerp(vector.Y.Low, vector.Y.High, .5),
            double.Lerp(vector.Z.Low, vector.Z.High, .5)).TryNormalizeDirection(out direction);
    }

    private static bool TryReadLine(ICurve3d curve, out RoundedVector3d start, out RoundedVector3d tangent)
    {
        switch (curve)
        {
            case LineSegment3d segment:
                start = new(segment.Start);
                tangent = new RoundedVector3d(segment.End) - start;
                return true;
            case Line3d line:
                start = new(line.Origin);
                tangent = new(line.Direction);
                return true;
            default:
                start = tangent = default;
                return false;
        }
    }
}
