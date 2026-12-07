// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sphere_span_image and sphere_span_sweep in SolidCore's intersect/surface_intersector/sphere_span.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The outcome of a model-space bound for the clamped lift of a sphere trace span.</summary>
public enum SphereTraceImageStatus
{
    /// <summary>The gap is bounded by the requested tolerance.</summary>
    Certified,
    /// <summary>A pointwise lower bound exceeds the tolerance.</summary>
    OffCurve,
    /// <summary>The subdivision limit was reached.</summary>
    SubdivisionLimit,
    /// <summary>A numerical enclosure could not be evaluated.</summary>
    EnclosureUnavailable,
}

/// <summary>The result of bounding a paired spherical span.</summary>
/// <param name="Status">The outcome of the check.</param>
/// <param name="UpperBound">The certified model distance when successful, otherwise null.</param>
public readonly record struct SphereTraceImage(SphereTraceImageStatus Status, double? UpperBound = null);

/// <summary>Classifies the longitude parameter of a spherical trace against its spatial guide.</summary>
public enum SphereTraceLongitude
{
    /// <summary>A pole end or an unproved sign of spatial longitude leaves the trim unconstrained.</summary>
    Unconstrained,
    /// <summary>The longitude coordinate is certified monotone.</summary>
    Monotone,
    /// <summary>The longitude coordinate can turn back on a guide with strictly monotone longitude.</summary>
    MayTurnBack,
}

/// <summary>Certifies the lift and longitude of paired Bézier spans on a named spherical spline form.</summary>
public static partial class SphereTraceChecks
{
    private const int MaximumImageDepth = 8;

    /// <summary>Bounds the distance between a spatial Bézier span and the image of a cubic UV span at equal parameters.</summary>
    /// <param name="sphere">A form built from a <see cref="SphereFaceLabel"/>. The active spline rectangle supplies the clamp limits.</param>
    /// <param name="space">A polynomial or positive-weight rational Bézier span.</param>
    /// <param name="uv">Four finite Cartesian control points in spline coordinates. The UV span uses the spatial interval.</param>
    /// <param name="tolerance">The finite nonnegative model distance to certify.</param>
    /// <returns>A bound on the clamped UV image, or the reason a certificate could not be obtained.</returns>
    /// <exception cref="ArgumentException">The form or span does not satisfy the stated shape and finiteness requirements.</exception>
    /// <exception cref="ArgumentNullException">The form or spatial span is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static SphereTraceImage CheckImage(SurfaceSplineForm sphere, BSplineCurve space, ReadOnlySpan<Point2d> uv, double tolerance)
    {
        _ = ReadSphereFrame(sphere);
        ValidateBezier(space, uv);
        ValidateImageTolerance(tolerance);
        return CheckImageCore(sphere.Spline, space, uv, tolerance);
    }

    /// <summary>Tests the UV longitude where the guide's model-space longitude has a strict derivative sign.</summary>
    /// <param name="sphere">A form built from a <see cref="SphereFaceLabel"/>.</param>
    /// <param name="space">A polynomial or positive-weight rational Bézier span.</param>
    /// <param name="uv">Four finite Cartesian control points in spline coordinates.</param>
    /// <returns>The status of the longitude coordinate. Either monotone direction is permitted.</returns>
    /// <exception cref="ArgumentException">The form or span does not satisfy the stated shape and finiteness requirements.</exception>
    /// <exception cref="ArgumentNullException">The form or spatial span is null.</exception>
    public static SphereTraceLongitude CheckLongitude(SurfaceSplineForm sphere, BSplineCurve space, ReadOnlySpan<Point2d> uv)
    {
        var frame = ReadSphereFrame(sphere);
        ValidateBezier(space, uv);
        return CheckLongitudeCore(frame, sphere.Spline.ActiveSurfaceBounds.V, space.ControlPoints, space.Weights, uv);
    }

    private static SphereTraceImage CheckImageCore(BSplineSurface sphere, BSplineCurve space, ReadOnlySpan<Point2d> uv, double tolerance)
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(uv[i].X, uv[i].Y, 0);
        var a = space.DomainStart;
        var b = space.DomainEnd;
        var parameters = new BSplineCurve(3, controls, [a, a, a, a, b, b, b, b]);
        var domain = sphere.ActiveSurfaceBounds;
        if (!ReadGap(a, out var first) || !ReadGap(b, out var last))
            return new(SphereTraceImageStatus.EnclosureUnavailable);
        if (first.Low > tolerance || last.Low > tolerance)
            return new(SphereTraceImageStatus.OffCurve);

        var queue = new Queue<ImagePiece>();
        queue.Enqueue(new(a, first.High, b, last.High, 0));
        var bound = 0d;
        while (queue.TryDequeue(out var piece))
        {
            if (TryBound(piece, out var upper) && upper <= tolerance)
            {
                bound = Math.Max(bound, upper);
                continue;
            }
            var mid = double.Lerp(piece.Start, piece.End, .5);
            if (piece.Depth == MaximumImageDepth || !(piece.Start < mid && mid < piece.End))
                return new(SphereTraceImageStatus.SubdivisionLimit);
            if (!ReadGap(mid, out var gap))
                return new(SphereTraceImageStatus.EnclosureUnavailable);
            if (gap.Low > tolerance)
                return new(SphereTraceImageStatus.OffCurve);
            queue.Enqueue(new(piece.Start, piece.StartGap, mid, gap.High, piece.Depth + 1));
            queue.Enqueue(new(mid, gap.High, piece.End, piece.EndGap, piece.Depth + 1));
        }
        return new(SphereTraceImageStatus.Certified, bound);

        bool ReadGap(double t, out Interval gap)
        {
            gap = default;
            if (!ReadCurve(parameters, t, 0, out var p) || !ReadCurve(space, t, 0, out var c) ||
                !SurfaceCertification.TryReadGapSurfaceJet(sphere, Clamp(p.Position.X, domain.U), Clamp(p.Position.Y, domain.V), 0, out var s))
                return false;
            gap = (c.Position - s.Position).ScaledLength();
            return gap.IsFinite;
        }

        bool TryBound(ImagePiece piece, out double upper)
        {
            upper = double.PositiveInfinity;
            var parameter = new Interval(piece.Start, piece.End);
            var width = ((Interval)piece.End).TightSubtract(piece.Start);
            if (!ReadCurve(parameters, parameter, 2, out var p))
                return false;
            var u = Clamp(p.Position.X, domain.U);
            var v = Clamp(p.Position.Y, domain.V);
            var du = ClampSlope(p.Position.X, p.First.X, domain.U, out var linearU);
            var dv = ClampSlope(p.Position.Y, p.First.Y, domain.V, out var linearV);
            Interval correction;
            if (linearU && linearV && SurfaceCertification.TryReadGapSurfaceJet(sphere, u, v, 2, out var s) &&
                ReadCurve(space, parameter, 2, out var c))
            {
                var ddu = du == default ? default : p.Second.X;
                var ddv = dv == default ? default : p.Second.Y;
                var lift = s.UU * du.Square() + s.UV * (2 * du * dv) + s.VV * dv.Square() + s.U * ddu + s.V * ddv;
                // The residual differs from linear interpolation of its endpoints by at most h²/8 times its curvature bound.
                correction = width.Square() * (c.Second - lift).ScaledLength() / 8;
            }
            else if (SurfaceCertification.TryReadGapSurfaceJet(sphere, u, v, 1, out var s1) &&
                ReadCurve(space, parameter, 1, out var c1))
            {
                // At a clamp entry or a surface knot the lift is continuous and its slope is bounded on either side.
                correction = width * (c1.First - s1.U * du - s1.V * dv).ScaledLength() / 2;
            }
            else
                return false;
            upper = ((Interval)Math.Max(piece.StartGap, piece.EndGap) + correction).High;
            return double.IsFinite(upper);
        }
    }

    internal static SphereTraceLongitude CheckLongitudeCore(Frame3d frame, ParameterInterval latitude,
        ReadOnlySpan<Point3d> spatial, ReadOnlySpan<double> weights, ReadOnlySpan<Point2d> uv)
    {
        if (AtLatitudeEnd(uv[0].Y, latitude) || AtLatitudeEnd(uv[^1].Y, latitude) ||
            !HasStrictSpatialLongitude(frame, spatial, weights))
            return SphereTraceLongitude.Unconstrained;

        var b0 = ExactDifference(uv[1].X, uv[0].X);
        var b1 = ExactDifference(uv[2].X, uv[1].X);
        var b2 = ExactDifference(uv[3].X, uv[2].X);
        return KeepsSign(b0, b1, b2) || KeepsSign(Negate(b0), Negate(b1), Negate(b2))
            ? SphereTraceLongitude.Monotone : SphereTraceLongitude.MayTurnBack;

        static bool AtLatitudeEnd(double value, ParameterInterval range) => value <= range.Min || value >= range.Max;
        static Interval Negate(Interval value) => new(-value.High, -value.Low);
        static bool KeepsSign(Interval a, Interval b, Interval c) => a.Low >= 0 && c.Low >= 0 &&
            (b.Low >= 0 || (b * b).High <= (a * c).Low);
    }

    private static bool HasStrictSpatialLongitude(Frame3d frame, ReadOnlySpan<Point3d> spatial, ReadOnlySpan<double> weights)
    {
        var count = spatial.Length;
        Span<Interval> x = count <= 64 ? stackalloc Interval[count] : new Interval[count];
        Span<Interval> y = count <= 64 ? stackalloc Interval[count] : new Interval[count];
        Span<Interval> dx = count <= 64 ? stackalloc Interval[count - 1] : new Interval[count - 1];
        Span<Interval> dy = count <= 64 ? stackalloc Interval[count - 1] : new Interval[count - 1];
        var origin = new RoundedVector3d(frame.Origin);
        var ex = new RoundedVector3d(frame.XAxis);
        var ey = new RoundedVector3d(frame.YAxis);
        for (var i = 0; i < spatial.Length; i++)
        {
            var local = new RoundedVector3d(spatial[i]) - origin;
            var weight = weights.IsEmpty ? 1 : weights[i];
            x[i] = local.Dot(ex).TightMultiply(weight);
            y[i] = local.Dot(ey).TightMultiply(weight);
            if (i != 0)
            {
                dx[i - 1] = x[i] - x[i - 1];
                dy[i - 1] = y[i] - y[i - 1];
            }
        }
        // A positive rational denominator divides the angular rate by its square, preserving the sign of X Y′ − Y X′.
        var forward = RoundedBernstein.Product(x, dy);
        var backward = RoundedBernstein.Product(y, dx);
        var positive = true;
        var negative = true;
        for (var i = 0; i < forward.Length; i++)
        {
            var rate = forward[i] - backward[i];
            positive &= rate.Low > 0;
            negative &= rate.High < 0;
        }
        return positive || negative;
    }

    private static Interval ExactDifference(double a, double b)
    {
        var difference = a - b;
        var part = difference - a;
        var error = (a - (difference - part)) + (-b - part);
        return error == 0 && double.IsFinite(difference) ? difference : (Interval)a - b;
    }

    private static bool ReadCurve(BSplineCurve curve, Interval parameter, int order, out SurfaceCertification.GapCurveJet jet) =>
        SurfaceCertification.TryReadGapCurveJet(curve, parameter, order, SplineKnotSide.Right, out jet);

    private static Interval Clamp(Interval x, ParameterInterval domain) => new(domain.Clamp(x.Low), domain.Clamp(x.High));

    private static Interval ClampSlope(Interval raw, Interval slope, ParameterInterval domain, out bool linear)
    {
        var outside = raw.High <= domain.Min || raw.Low >= domain.Max;
        linear = outside || raw.Low >= domain.Min && raw.High <= domain.Max;
        return outside ? default : linear ? slope : slope.Hull(default);
    }

    private static Frame3d ReadSphereFrame(SurfaceSplineForm sphere)
    {
        ArgumentNullException.ThrowIfNull(sphere);
        return sphere.Label is SphereFaceLabel label ? label.Frame :
            throw new ArgumentException("A spherical spline form is required.", nameof(sphere));
    }

    private static void ValidateImageTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static void ValidateBezier(BSplineCurve space, ReadOnlySpan<Point2d> uv)
    {
        ArgumentNullException.ThrowIfNull(space);
        if (space.ControlPoints.Length != space.Degree + 1 || space.Knots[0] != space.DomainStart ||
            space.Knots[^1] != space.DomainEnd || !double.IsFinite(space.DomainEnd - space.DomainStart))
            throw new ArgumentException("A single Bézier span with a finite interval is required.", nameof(space));
        if (uv.Length != 4)
            throw new ArgumentException("A cubic UV span requires four controls.", nameof(uv));
        foreach (var point in uv)
            if (!point.IsFinite)
                throw new ArgumentException("A UV control point is nonfinite.", nameof(uv));
    }

    private readonly record struct ImagePiece(double Start, double StartGap, double End, double EndGap, int Depth);
}
