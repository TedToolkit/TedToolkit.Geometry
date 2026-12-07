// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/contact.rs NativeSupport::disjoint and curve/ellipse.rs RadialSupport.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Certifies that two curve intervals are separated beyond a model-space tolerance.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstRange">The finite interval selected on the first curve.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondRange">The finite interval selected on the second curve.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True only when a radial or directional bound proves separation for all paired locations.</returns>
    /// <remarks>At least one curve must be circular or elliptical. An analytic conic contributes its entire support, even when trimmed.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    public static bool ProvesSeparationFrom(this ICurve3d first, ParameterInterval firstRange,
        ICurve3d second, ParameterInterval secondRange, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!IsSurfaceBandTolerance(tolerance) || !IsActiveRange(first, firstRange) || !IsActiveRange(second, secondRange))
            return false;
        if (TryReadSeparationEllipse(first, out var firstEllipse))
        {
            if (TryReadSeparationEllipse(second, out var secondEllipse))
                return ProvesEllipsesSeparate(firstEllipse, secondEllipse, tolerance);
            return ProvesEllipseAndProfileSeparate(firstEllipse, second, secondRange, tolerance);
        }
        return TryReadSeparationEllipse(second, out var ellipse) &&
            ProvesEllipseAndProfileSeparate(ellipse, first, firstRange, tolerance);
    }

    /// <summary>Certifies that a point and an entire curve interval are separated beyond a model-space tolerance.</summary>
    /// <param name="curve">The curve to test.</param>
    /// <param name="range">The finite interval selected on the curve.</param>
    /// <param name="point">The finite fixed point.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True only when a radial or directional bound proves separation for the entire interval.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    public static bool ProvesSeparationFrom(this ICurve3d curve, ParameterInterval range, Point3d point, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!point.IsFinite || !IsSurfaceBandTolerance(tolerance) || !IsActiveRange(curve, range))
            return false;

        var pointSize = CoordinateScale(point);
        if (TryReadSeparationEllipse(curve, out var ellipse))
        {
            if (ellipse.TryGetRadii(out var radii) &&
                ProvesRadialSeparation(ellipse.Frame.Origin, radii, point, default, tolerance))
                return true;
            return TryReadSurfaceBandAxis(ellipse.Frame.XAxis, ellipse.Frame.YAxis, out var normal) &&
                IsSeparatedPastReach(ellipse.Project(point, normal), tolerance, Math.Max(pointSize, ellipse.Size));
        }
        return TryReadBandProfile(curve, range, out var nets) && TryChooseHullProjection(nets, out var axis) &&
            TryProjectBandProfile(nets, point, axis, out var rangeFromPoint, out var curveSize) &&
            IsSeparatedPastReach(rangeFromPoint, tolerance, Math.Max(pointSize, curveSize));
    }

    private static bool ProvesEllipsesSeparate(SeparationEllipse first, SeparationEllipse second, double tolerance)
    {
        if (first.TryGetRadii(out var a) && second.TryGetRadii(out var b) &&
            ProvesRadialSeparation(first.Frame.Origin, a, second.Frame.Origin, b, tolerance))
            return true;
        var size = Math.Max(first.Size, second.Size);
        return ProvesWithAxis(first, second, size, tolerance) || ProvesWithAxis(second, first, size, tolerance);

        static bool ProvesWithAxis(SeparationEllipse first, SeparationEllipse second, double size, double tolerance) =>
            TryReadSurfaceBandAxis(first.Frame.XAxis, first.Frame.YAxis, out var axis) &&
            IsSeparatedPastReach(first.Project(first.Frame.Origin, axis) - second.Project(first.Frame.Origin, axis), tolerance, size);
    }

    private static bool ProvesEllipseAndProfileSeparate(SeparationEllipse ellipse, ICurve3d curve,
        ParameterInterval range, double tolerance)
    {
        var origin = ellipse.Frame.Origin;
        return TryReadSurfaceBandAxis(ellipse.Frame.XAxis, ellipse.Frame.YAxis, out var axis) &&
            TryReadBandProfile(curve, range, out var nets) &&
            TryProjectBandProfile(nets, origin, axis, out var projection, out var size) &&
            IsSeparatedPastReach(ellipse.Project(origin, axis) - projection, tolerance, Math.Max(size, ellipse.Size));
    }

    private static bool ProvesRadialSeparation(Point3d first, Interval firstRadius, Point3d second, Interval secondRadius,
        double tolerance)
    {
        var centerGap = (new RoundedVector3d(first) - new RoundedVector3d(second)).ScaledLength();
        var outside = centerGap - firstRadius.High - secondRadius.High;
        var firstEnclosesSecond = (Interval)firstRadius.Low - secondRadius.High - centerGap;
        var secondEnclosesFirst = (Interval)secondRadius.Low - firstRadius.High - centerGap;
        var scale = ((Interval)Math.Max(CoordinateScale(first), CoordinateScale(second)) +
            Math.Max(firstRadius.High, secondRadius.High)).High;
        var reach = ((Interval)scale * SurfaceBandRoundoff + tolerance).High;
        return double.IsFinite(reach) && centerGap.IsFinite &&
            Math.Max(outside.Low, Math.Max(firstEnclosesSecond.Low, secondEnclosesFirst.Low)) > reach;
    }

    private static bool TryChooseHullProjection(List<RoundedSplineControl[]> nets, out RoundedVector3d axis)
    {
        axis = default;
        var best = default(Vector3d);
        var area = 0d;
        foreach (var net in nets)
        for (var i = 2; i < net.Length; i++)
        {
            var first = ReadMidpoint(net[i - 2]);
            var second = ReadMidpoint(net[i - 1]);
            var third = ReadMidpoint(net[i]);
            var candidate = second.OffsetFrom(first).Cross(third.OffsetFrom(first));
            var length = candidate.Length;
            if (!(length > area && double.IsFinite(length)))
                continue;
            area = length;
            best = candidate;
        }
        if (area == 0)
            return false;
        var direction = new RoundedVector3d(best);
        axis = direction / direction.ScaledLength();
        return axis.IsFinite;

        static Point3d ReadMidpoint(RoundedSplineControl control)
        {
            var point = control.Project();
            return new(Midpoint(point.X), Midpoint(point.Y), Midpoint(point.Z));

            static double Midpoint(Interval value) => .5 * value.Low + .5 * value.High;
        }
    }

    private static bool TryReadSeparationEllipse(ICurve3d curve, out SeparationEllipse ellipse)
    {
        var supplied = TryReadSurfaceBandEllipse(curve, out var frame, out var xRadius, out var yRadius);
        ellipse = new(frame, xRadius, yRadius);
        return supplied && frame.Origin.IsFinite;
    }

    private readonly record struct SeparationEllipse(Frame3d Frame, double XRadius, double YRadius)
    {
        internal double Size => ((Interval)CoordinateScale(Frame.Origin) + CoordinateScale(AxisX) + CoordinateScale(AxisY)).High;

        private RoundedVector3d AxisX => new RoundedVector3d(Frame.XAxis) * XRadius;
        private RoundedVector3d AxisY => new RoundedVector3d(Frame.YAxis) * YRadius;

        internal Interval Project(Point3d origin, RoundedVector3d axis) =>
            ProjectEllipse(new RoundedVector3d(Frame.Origin) - new RoundedVector3d(origin), AxisX, AxisY, axis);

        internal bool TryGetRadii(out Interval radii)
        {
            radii = default;
            if (Frame.CheckAxes() != FrameAxisIssues.None)
                return false;
            var x = new RoundedVector3d(Frame.XAxis);
            var y = new RoundedVector3d(Frame.YAxis);
            var diagonal = Math.Max((x.LengthSquared() - 1).Magnitude, (y.LengthSquared() - 1).Magnitude);
            var error = ((Interval)diagonal + x.Dot(y).Magnitude).High;
            var stretch = SurfaceBandSquareRoot((Interval)1 + new Interval(-error, error));
            radii = new Interval(Math.Min(XRadius, YRadius), Math.Max(XRadius, YRadius)) * stretch;
            return radii.IsFinite && radii.Low > 0;
        }
    }
}
