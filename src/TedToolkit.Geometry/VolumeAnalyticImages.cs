// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular and cylindrical image cases in surface/bend_volume.rs and unbend_volume.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BendVolume
{
    internal bool TryGetArcImage(ICurve3d source, VolumeInputSpace inputSpace, out CircularArc3d arc)
    {
        arc = default;
        var form = CurveInVolume3d.ReadSplineSource(source);
        if (form is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var cartesian))
            form = cartesian;
        if (form is not BSplineCurve spline ||
            !TryReadConstantCoordinate(spline.ControlPoints, inputSpace, 0, out var radius) ||
            !TryReadConstantCoordinate(spline.ControlPoints, inputSpace, 2, out var height) ||
            !TryReadOrderedSweep(spline, inputSpace, out var start, out var end))
            return false;
        var sweep = end - start;
        if (sweep == 0 || Math.Abs(sweep) > Math.Tau)
            return false;

        var (sine, cosine) = Math.SinCos(start);
        var x = Frame.ToWorld(new Vector3d(cosine, sine, 0));
        var y = Frame.ToWorld(new Vector3d(-sine, cosine, 0)).Scale(Math.Sign(sweep));
        if (!Frame3d.TryCreate(Frame.ToWorld(new Point3d(0, 0, height)), x, y, out var circleFrame))
            return false;
        arc = new(new(circleFrame, radius), 0, Math.Abs(sweep));
        return true;
    }

    internal bool TryGetCylinderImage(ISurface3d source, Bounds2d domain, VolumeInputSpace inputSpace,
        [NotNullWhen(true)] out VolumeSurfaceImage? image)
    {
        image = null;
        var plane = source as PlanarSurface3d ?? SurfaceParameterCurves.TryReadAffinePatch(source, relativeTolerance: 0);
        if (plane is null)
            return false;
        var u = inputSpace == VolumeInputSpace.Parameters ? plane.AxisU : Frame.ToLocal(plane.AxisU);
        var v = inputSpace == VolumeInputSpace.Parameters ? plane.AxisV : Frame.ToLocal(plane.AxisV);
        var placed = inputSpace == VolumeInputSpace.Model;
        var direct = VolumeAnalyticImages.IsAlong(u, 1, placed) && VolumeAnalyticImages.IsAlong(v, 2, placed);
        var swapped = VolumeAnalyticImages.IsAlong(u, 2, placed) && VolumeAnalyticImages.IsAlong(v, 1, placed);
        if (!direct && !swapped)
            return false;

        var min = domain.Min;
        var max = domain.Max;
        ReadOnlySpan<Point3d> corners = [plane.Evaluate(min.X, min.Y), plane.Evaluate(min.X, max.Y),
            plane.Evaluate(max.X, min.Y), plane.Evaluate(max.X, max.Y)];
        if (!TryReadConstantCoordinate(corners, inputSpace, 0, out var radius))
            return false;
        var first = VolumeAnalyticImages.ReadParameters(this, corners[0], inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, corners[^1], inputSpace);
        if (!ContainsParameters(first) || !ContainsParameters(last))
            return false;
        var angles = new ParameterInterval(first.Y / NeutralRadius, last.Y / NeutralRadius);
        var heights = new ParameterInterval(first.Z, last.Z);
        if (!(angles.Length > 0 && heights.Length > 0 && double.IsFinite(heights.Length)))
            return false;
        var reversed = direct ? Math.Sign(u.Y) != Math.Sign(v.Z) : Math.Sign(u.Z) == Math.Sign(v.Y);
        image = new(new CylinderSurface3d(Frame, radius), new(angles, heights), reversed);
        return true;
    }

    private bool TryReadOrderedSweep(BSplineCurve spline, VolumeInputSpace inputSpace, out double start, out double end)
    {
        var first = VolumeAnalyticImages.ReadParameters(this, spline.Evaluate(spline.DomainStart), inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, spline.Evaluate(spline.DomainEnd), inputSpace);
        start = first.Y / NeutralRadius;
        end = last.Y / NeutralRadius;
        if (start == end || !ContainsParameters(first) || !ContainsParameters(last))
            return false;
        var knots = spline.Knots;
        for (var i = spline.Degree + 1; i < spline.ControlPoints.Length; i++)
            if (knots[i] > spline.DomainStart && knots[i] < spline.DomainEnd && knots[i] == knots[i - spline.Degree])
                return false;

        // An ordered positive-weight control polygon covers the angular interval without reversing.
        var sense = Math.Sign(end - start);
        var previous = double.NegativeInfinity;
        foreach (var control in spline.ControlPoints)
        {
            var point = VolumeAnalyticImages.ReadParameters(this, control, inputSpace);
            var oriented = sense * point.Y;
            if (!ContainsParameters(point) || oriented < previous)
                return false;
            previous = oriented;
        }
        return true;
    }
}

public sealed partial class UnbendVolume
{
    internal bool TryGetLineImage(CircularArc3d source, VolumeInputSpace inputSpace, out LineSegment3d line)
    {
        line = default;
        if (!VolumeAnalyticImages.TryReadCoaxialFrame(this, source.Circle.Frame, source.Circle.Radius, inputSpace, out var sense))
            return false;
        var first = VolumeAnalyticImages.ReadParameters(this, source.Circle.Evaluate(source.StartAngleRadians), inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, source.Circle.Evaluate(source.EndAngleRadians), inputSpace);
        var width = source.EndAngleRadians - source.StartAngleRadians;
        if (!VolumeAnalyticImages.TryReadContinuousAngles(first, last, sense, width, out _, out _))
            return false;
        var start = Evaluate(first);
        var end = Evaluate(last);
        if (start == end)
            return false;
        line = new(start, end);
        return true;
    }

    internal bool TryGetPlaneImage(CylinderSurface3d source, Bounds2d domain, VolumeInputSpace inputSpace,
        [NotNullWhen(true)] out VolumeSurfaceImage? image)
    {
        image = null;
        if (!VolumeAnalyticImages.TryReadCoaxialFrame(this, source.Frame, source.Radius, inputSpace, out var sense))
            return false;
        var first = VolumeAnalyticImages.ReadParameters(this, source.Evaluate(domain.Min.X, domain.Min.Y), inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, source.Evaluate(domain.Max.X, domain.Max.Y), inputSpace);
        if (!VolumeAnalyticImages.TryReadContinuousAngles(first, last, sense, domain.Width, out var a, out var b))
            return false;

        var length = new ParameterInterval(a * NeutralRadius, b * NeutralRadius);
        var height = new ParameterInterval(first.Z, last.Z);
        if (!TryCreateImagePlane(source.Radius, length, height, out var plane))
            return false;
        image = new(plane, new(length, height), false);
        return true;
    }

    internal bool TryGetLineImagePieces(CircularArc3d source, VolumeInputSpace inputSpace, out VolumeCurveImagePiece[] pieces)
    {
        pieces = [];
        if (!VolumeAnalyticImages.TryReadCoaxialFrame(this, source.Circle.Frame, source.Circle.Radius, inputSpace, out var sense))
            return false;
        var min = source.StartAngleRadians;
        var max = source.EndAngleRadians;
        var first = VolumeAnalyticImages.ReadParameters(this, source.Circle.Evaluate(min), inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, source.Circle.Evaluate(max), inputSpace);
        if (!VolumeAnalyticImages.TryReadInteriorCut(first, last, sense, min, max, out var cut, out var lowerLimit))
            return false;

        var start = Frame.ToWorld(new Point3d(source.Circle.Radius, Math.Atan2(first.Y, first.X) * NeutralRadius, first.Z));
        var end = Frame.ToWorld(new Point3d(source.Circle.Radius, Math.Atan2(last.Y, last.X) * NeutralRadius, first.Z));
        var before = Frame.ToWorld(new Point3d(source.Circle.Radius, lowerLimit * NeutralRadius, first.Z));
        var after = Frame.ToWorld(new Point3d(source.Circle.Radius, -lowerLimit * NeutralRadius, first.Z));
        if (!start.IsFinite || !end.IsFinite || !before.IsFinite || !after.IsFinite || start == before || after == end)
            return false;
        pieces = [new(new(min, cut), new LineSegment3d(start, before)), new(new(cut, max), new LineSegment3d(after, end))];
        return true;
    }

    internal bool TryGetPlaneImagePieces(CylinderSurface3d source, Bounds2d domain, VolumeInputSpace inputSpace,
        out VolumeSurfaceImagePiece[] pieces)
    {
        pieces = [];
        if (!VolumeAnalyticImages.TryReadCoaxialFrame(this, source.Frame, source.Radius, inputSpace, out var sense))
            return false;
        var min = domain.Min;
        var max = domain.Max;
        var first = VolumeAnalyticImages.ReadParameters(this, source.Evaluate(min.X, min.Y), inputSpace);
        var last = VolumeAnalyticImages.ReadParameters(this, source.Evaluate(max.X, max.Y), inputSpace);
        if (!VolumeAnalyticImages.TryReadInteriorCut(first, last, sense, min.X, max.X, out var cut, out var lowerLimit))
            return false;

        var before = new ParameterInterval(Math.Atan2(first.Y, first.X) * NeutralRadius, lowerLimit * NeutralRadius);
        var after = new ParameterInterval(-lowerLimit * NeutralRadius, Math.Atan2(last.Y, last.X) * NeutralRadius);
        var height = new ParameterInterval(first.Z, last.Z);
        if (!(after.Length > 0 && double.IsFinite(after.Length)) || !TryCreateImagePlane(source.Radius, before, height, out var plane))
            return false;
        CheckImageCorners(plane, after, height);
        pieces = [new(new(min.X, min.Y, cut, max.Y), new(plane, new(before, height), false)),
            new(new(cut, min.Y, max.X, max.Y), new(plane, new(after, height), false))];
        return true;
    }

    private bool TryCreateImagePlane(double radius, ParameterInterval length, ParameterInterval height,
        [NotNullWhen(true)] out PlanarSurface3d? plane)
    {
        plane = null;
        var origin = Frame.ToWorld(new Point3d(radius, 0, 0));
        if (!(length.Length > 0 && double.IsFinite(length.Length) && height.Length > 0 && double.IsFinite(height.Length)) || !origin.IsFinite)
            return false;
        plane = new(origin, Frame.YAxis, Frame.ZAxis);
        CheckImageCorners(plane, length, height);
        return true;
    }

    private static void CheckImageCorners(PlanarSurface3d plane, ParameterInterval length, ParameterInterval height)
    {
        plane.Evaluate(length.Min, height.Min);
        plane.Evaluate(length.Min, height.Max);
        plane.Evaluate(length.Max, height.Min);
        plane.Evaluate(length.Max, height.Max);
    }
}

internal static class VolumeAnalyticImages
{
    private const double Roundoff = 32 * 2.220446049250313e-16;

    internal static Point3d ReadParameters(VolumeMap3d map, Point3d point, VolumeInputSpace inputSpace) =>
        inputSpace == VolumeInputSpace.Parameters ? point : map.ReadProjectionPoint(point);

    internal static bool IsAlong(Vector3d vector, int direction, bool allowRoundoff = true)
    {
        var component = Math.Abs(direction == 1 ? vector.Y : vector.Z);
        var transverse = Math.Max(Math.Abs(vector.X), Math.Abs(direction == 1 ? vector.Z : vector.Y));
        return component > 0 && transverse <= (allowRoundoff ? Roundoff * component : 0);
    }

    internal static bool TryReadCoaxialFrame(UnbendVolume map, Frame3d frame, double radius, VolumeInputSpace inputSpace,
        out int sense)
    {
        sense = 0;
        if (!frame.IsValid() || !frame.Origin.IsFinite || !(radius > map.SingularityTolerance))
            return false;
        var center = ReadParameters(map, frame.Origin, inputSpace);
        var axis = inputSpace == VolumeInputSpace.Parameters ? frame.ZAxis : map.Frame.ToLocal(frame.ZAxis);
        var scale = Math.Max(radius, frame.Origin.MaximumMagnitude);
        if (inputSpace == VolumeInputSpace.Model)
            scale = Math.Max(scale, map.Frame.Origin.MaximumMagnitude);
        if (!IsAlong(axis, 2) || Math.Max(Math.Abs(center.X), Math.Abs(center.Y)) > Roundoff * scale)
            return false;
        sense = Math.Sign(axis.Z);
        return true;
    }

    internal static bool TryReadContinuousAngles(Point3d first, Point3d last, int sense, double width,
        out double start, out double end)
    {
        start = Math.Atan2(first.Y, first.X);
        end = Math.Atan2(last.Y, last.X);
        if (!(width > 0 && width < Math.Tau))
            return false;
        var expectedEnd = start + sense * width;
        return expectedEnd >= -Math.PI - Roundoff && expectedEnd <= Math.PI + Roundoff &&
            Math.Abs(expectedEnd - end) <= Roundoff * Math.PI;
    }

    internal static bool TryReadInteriorCut(Point3d first, Point3d last, int sense, double min, double max,
        out double cut, out double lowerLimit)
    {
        cut = default;
        lowerLimit = sense * Math.PI;
        var width = max - min;
        if (!first.IsFinite || !last.IsFinite || !(width > 0 && width < Math.Tau))
            return false;
        var start = Math.Atan2(first.Y, first.X);
        var end = Math.Atan2(last.Y, last.X);
        var distanceToCut = Math.PI - sense * start;
        var distanceAfterCut = width - distanceToCut;
        var tolerance = Roundoff * Math.PI;
        if (!(distanceToCut > tolerance && distanceAfterCut > tolerance) ||
            Math.Abs(end - (start + sense * (width - Math.Tau))) > tolerance)
            return false;
        cut = min + distanceToCut;
        return min < cut && cut < max;
    }
}
