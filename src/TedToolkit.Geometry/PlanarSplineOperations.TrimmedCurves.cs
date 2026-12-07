// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/spline_projection.rs and the exact run reader in SolidCore's prism/read.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Controls the projection of a bounded spatial curve.</summary>
/// <param name="Reversed">Whether to traverse from the maximum source parameter toward the minimum.</param>
/// <param name="RequireParallel">Whether all controls must lie in one plane parallel to the target within tolerance.</param>
/// <param name="Tolerance">The optional positive finite model-space tolerance for endpoint and plane checks.</param>
public readonly record struct BoundedCurveProjectionOptions(bool Reversed = false, bool RequireParallel = false, double? Tolerance = null);

/// <summary>An ellipse in the target chart described by its principal axes.</summary>
/// <param name="Center">The projected center.</param>
/// <param name="MajorSemiAxis">The vector from the center to a major-axis endpoint, with length equal to the major radius.</param>
/// <param name="MinorRadius">The positive minor radius.</param>
public readonly record struct PlanarEllipseImage(Point2d Center, Vector2d MajorSemiAxis, double MinorRadius);

/// <summary>The exact planar image of a selected source interval.</summary>
/// <param name="Image">The projected spline with its optional complete linear extent.</param>
/// <param name="SourceInterval">The selected source parameter interval.</param>
/// <param name="IsReversed">Whether the planar spline runs from the maximum source parameter to the minimum.</param>
/// <param name="KeepsSourceParameters">Whether the planar spline uses the original parameter interval, reflected within its endpoints when reversed.</param>
/// <param name="FullEllipse">The analytic ellipse for a full-rank image of a verified closed conic, when available.</param>
public sealed record BoundedCurveProjection(PlanarSplineProjection Image, ParameterInterval SourceInterval, bool IsReversed,
    bool KeepsSourceParameters, PlanarEllipseImage? FullEllipse)
{
    /// <summary>Gets the spatial source arc proved on the selected spline interval, in the requested traversal direction.</summary>
    public CircularArc3d? CertifiedSourceArc { get; init; }
}

public static partial class PlanarSplineOperations
{
    /// <summary>Projects an exact bounded spatial curve into the target plane chart.</summary>
    /// <param name="source">A spatial curve with an exact positive-weight spline form over the interval.</param>
    /// <param name="interval">The finite source parameter interval of positive width.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="result">The directed projected spline and any analytic classification, or null on failure.</param>
    /// <param name="options">The traversal direction and optional parallel requirement.</param>
    /// <param name="expectedEndpoints">Optional world-space endpoints in traversal order. Both must agree within tolerance.</param>
    /// <returns>True if the source interval can be represented and projected exactly to the available precision.</returns>
    /// <remarks>Circular, elliptical, and hyperbolic arcs can have a rational spline parameter instead of the original conic parameter.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">The frame or the expected endpoints are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    public static bool TryProjectOntoPlane(this ICurve3d source, ParameterInterval interval, Frame3d target,
        [NotNullWhen(true)] out BoundedCurveProjection? result, BoundedCurveProjectionOptions options = default,
        (Point3d Start, Point3d End)? expectedEndpoints = null) =>
        TryProjectOntoPlane(source, null, interval, target, out result, options, expectedEndpoints);

    /// <summary>Projects an exact bounded spatial curve with an optional analytic conic label.</summary>
    /// <param name="source">The spatial curve in its original spline parameterization.</param>
    /// <param name="conicLabel">The circle or ellipse to verify on a complete spline. An unproved label supplies no classification.</param>
    /// <param name="interval">The finite source parameter interval of positive width.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="result">The exact projection or null when unavailable.</param>
    /// <param name="options">The traversal direction and optional parallel requirement.</param>
    /// <param name="expectedEndpoints">Optional world-space endpoints to verify, in traversal order.</param>
    /// <returns>True when the selected curve interval can be projected exactly.</returns>
    public static bool TryProjectOntoPlane(this ICurve3d source, ICurve3d? conicLabel, ParameterInterval interval, Frame3d target,
        [NotNullWhen(true)] out BoundedCurveProjection? result, BoundedCurveProjectionOptions options = default,
        (Point3d Start, Point3d End)? expectedEndpoints = null)
    {
        ValidateFrame(target, nameof(target));
        var domain = AnalyticCurvePointQueries.ValidateSearch(source, default, default, interval);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var tolerance = options.Tolerance ?? Brep.DefaultTolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        if (expectedEndpoints is { } ends && (!ends.Start.IsFinite || !ends.End.IsFinite))
            throw new ArgumentException("The expected endpoints must be finite.", nameof(expectedEndpoints));

        result = null;
        try
        {
            if (ExactCurveSplineForm.Read(source, domain) is not { } form)
                return false;
            var spline = form.Spline;
            if (!spline.IsClamped || form.Domain.Min != spline.DomainStart || form.Domain.Max != spline.DomainEnd)
                spline = spline.Extract(form.Domain);
            if (options.Reversed)
                spline = spline.Reverse();
            var controls = spline.ControlPoints;
            if (expectedEndpoints is { } endpoints && (controls[0].OffsetFrom(endpoints.Start).Length > tolerance ||
                controls[^1].OffsetFrom(endpoints.End).Length > tolerance))
                return false;
            if (options.RequireParallel && !IsParallelToPlane(controls, target.ZAxis, tolerance))
                return false;
            var image = Project(spline, target, null, findLinearExtent: true);
            var (ellipse, arc) = form.KeepsSourceParameters
                ? ReadSplineConicEvidence(form, spline, conicLabel, target)
                : (ReadFullEllipse(source, domain, target), null);
            result = new(image, domain, options.Reversed, form.KeepsSourceParameters, ellipse) { CertifiedSourceArc = arc };
            return true;
        }
        catch (Exception exception) when (exception is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool IsParallelToPlane(ReadOnlySpan<Point3d> points, Vector3d normal, double tolerance)
    {
        var origin = points[0];
        foreach (var point in points[1..])
        {
            var offset = point.OffsetFrom(origin);
            var height = Math.Abs(normal.Dot(offset));
            var roundoff = origin.MaximumMagnitude * (64 * Roundoff) + point.MaximumMagnitude * (64 * Roundoff);
            if (!(height + roundoff <= tolerance))
                return false;
        }
        return true;
    }

    private static PlanarEllipseImage? ReadFullEllipse(ICurve3d source, ParameterInterval domain, Frame3d target)
    {
        var turn = 64 * Roundoff;
        return source switch
        {
            Circle3d circle when Math.Abs(domain.Length - Math.Tau) <= turn => ProjectEllipse(circle.Frame, circle.Radius, circle.Radius, target),
            CircularArc3d arc when Math.Abs(domain.Length - Math.Tau) <= turn =>
                ProjectEllipse(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, target),
            Ellipse3d ellipse when Math.Abs(domain.Length - Math.Tau) <= turn =>
                ProjectEllipse(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, target),
            EllipticalArc3d arc when Math.Abs(Math.Abs(domain.Length * arc.SweepRadians) - Math.Tau) <= turn =>
                ProjectEllipse(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius, target),
            _ => null,
        };
    }

    private static PlanarEllipseImage? ProjectEllipse(Frame3d source, double radiusX, double radiusY, Frame3d target)
    {
        var u = new Vector2d(source.XAxis.Dot(target.XAxis) * radiusX, source.XAxis.Dot(target.YAxis) * radiusX);
        var v = new Vector2d(source.YAxis.Dot(target.XAxis) * radiusY, source.YAxis.Dot(target.YAxis) * radiusY);
        var scale = Math.Max(double.Hypot(u.X, u.Y), double.Hypot(v.X, v.Y));
        if (!(scale > 0 && double.IsFinite(scale)))
            return null;
        u = new(u.X / scale, u.Y / scale);
        v = new(v.X / scale, v.Y / scale);
        var xx = u.X * u.X + v.X * v.X;
        var yy = u.Y * u.Y + v.Y * v.Y;
        var xy = u.X * u.Y + v.X * v.Y;
        var major = Math.Sqrt((xx + yy + double.Hypot(xx - yy, 2 * xy)) * .5);
        var majorRadius = scale * major;
        var minorRadius = scale * (Math.Abs(u.Cross(v)) / major);
        var roundoff = (source.Origin.OffsetFrom(default).Length * (128 * Roundoff)) +
            target.Origin.OffsetFrom(default).Length * (128 * Roundoff) + majorRadius * (128 * Roundoff);
        if (!(minorRadius > Math.Max(1e-7, roundoff) && double.IsFinite(majorRadius)))
            return null;
        var (sin, cos) = Math.SinCos(.5 * Math.Atan2(2 * xy, xx - yy));
        return new(target.DropToPlane(source.Origin), new(majorRadius * cos, majorRadius * sin), minorRadius);
    }
}
