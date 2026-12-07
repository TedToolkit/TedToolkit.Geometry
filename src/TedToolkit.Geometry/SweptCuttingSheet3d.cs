// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/curve_sweep.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A closest point on a supporting face and its normal.</summary>
/// <param name="Point">The point on the face.</param>
/// <param name="Normal">The surface normal at the point.</param>
public readonly record struct SweepFaceFoot3d(Point3d Point, Vector3d Normal);

/// <summary>A point on the cut curve and the candidate feet on the faces it crosses.</summary>
/// <param name="Point">The point on the curve.</param>
/// <param name="Feet">The surface feet in priority order when distances tie.</param>
public readonly record struct CuttingSweepSample3d(Point3d Point, ReadOnlyMemory<SweepFaceFoot3d> Feet);

/// <summary>The result of resolving a direction for a swept cut.</summary>
public enum CuttingSweepDirectionStatus
{
    /// <summary>A direction was resolved.</summary>
    Success,
    /// <summary>No valid foot or explicit direction was available.</summary>
    NoFace,
    /// <summary>The direction was invalid or the selected normals canceled.</summary>
    NoDirection,
    /// <summary>The direction was within one degree of the tangent planes at all selected feet.</summary>
    AlongFace,
}

/// <summary>A plane strip extending along the sweep direction and bounded transversely by a line segment.</summary>
/// <param name="Frame">The frame located at the start of the line. X is along the sweep and Y is transverse.</param>
/// <param name="Width">The transverse width along Y.</param>
public readonly record struct SweptLineStrip3d(Frame3d Frame, double Width);

/// <summary>The cylindrical strip obtained by sweeping an arc parallel to its axis.</summary>
/// <param name="Center">The center of the original arc.</param>
/// <param name="RadialX">The unit direction from the center to the start of the arc.</param>
/// <param name="RadialY">The arc axis crossed with the first radial direction.</param>
/// <param name="Radius">The radius of the arc.</param>
/// <param name="Angles">The increasing angular range in radians.</param>
/// <param name="LeftIsInside">Whether the side left of the directed cut faces into the cylinder.</param>
public readonly record struct SweptArcStrip3d(Point3d Center, Vector3d RadialX, Vector3d RadialY, double Radius,
    ParameterInterval Angles, bool LeftIsInside);

/// <summary>Constructs and orients sheets swept along a fixed direction for cutting with a spatial curve.</summary>
public static partial class SweptCuttingSheet3d
{
    /// <summary>The sine of the minimum crossing angle between a sweep and a face tangent plane.</summary>
    public const double MinimumCrossingSine = 0.017452406437283512;

    private const double GeometricTolerance = 1e-9;

    /// <summary>Resolves a sweep direction from a caller-supplied vector or the mean normal of the nearest feet.</summary>
    /// <param name="samples">The curve samples and candidate feet. Each sample contributes at most one normal.</param>
    /// <param name="direction">The unit direction on success.</param>
    /// <param name="requestedDirection">An optional overriding direction. When given, it can be used without samples.</param>
    public static CuttingSweepDirectionStatus ResolveDirection(ReadOnlySpan<CuttingSweepSample3d> samples, out Vector3d direction,
        Vector3d? requestedDirection = null)
    {
        direction = default;
        var normals = new List<Vector3d>(samples.Length);
        Vector3d mean = default;
        foreach (var sample in samples)
        {
            if (!sample.Point.IsFinite)
                continue;
            SweepFaceFoot3d? closest = null;
            var distance = double.PositiveInfinity;
            foreach (var foot in sample.Feet.Span)
            {
                if (!foot.Point.IsFinite || !double.IsFinite(foot.Normal.Length))
                    continue;
                var gap = foot.Point.OffsetFrom(sample.Point).Length;
                if (closest is not null && gap >= distance)
                    continue;
                closest = foot;
                distance = gap;
            }
            if (closest is not { } selected || !selected.Normal.TryUnitize(out var normal))
                continue;
            normals.Add(normal);
            mean = mean.Add(normal);
        }
        if (normals.Count == 0 && requestedDirection is null)
            return CuttingSweepDirectionStatus.NoFace;
        if (!(requestedDirection ?? mean).TryUnitize(out var unit))
            return CuttingSweepDirectionStatus.NoDirection;
        if (normals.Count != 0 && normals.TrueForAll(normal => Math.Abs(unit.Dot(normal)) < MinimumCrossingSine))
            return CuttingSweepDirectionStatus.AlongFace;
        direction = unit;
        return CuttingSweepDirectionStatus.Success;
    }

    /// <summary>Creates a plane strip by sweeping the directed line segment.</summary>
    /// <param name="line">The finite line segment, with distinct endpoints.</param>
    /// <param name="direction">The sweep direction, normalized by the operation.</param>
    /// <param name="strip">The strip with its normal toward the left of the cut, on success.</param>
    public static bool TryCreateLineStrip(LineSegment3d line, Vector3d direction, out SweptLineStrip3d strip)
    {
        strip = default;
        var delta = line.End.OffsetFrom(line.Start);
        if (!direction.TryUnitize(out var u) || !delta.TryGetLengthAndDirection(out var whole, out var tangent) ||
            !double.IsFinite(whole) || tangent.Cross(u).Length <= GeometricTolerance ||
            !tangent.Subtract(u.Scale(tangent.Dot(u))).TryNormalizeDirection(out var v))
            return false;
        var width = delta.Dot(v);
        if (!(width > 0 && double.IsFinite(width)) || !Frame3d.TryReadOrthonormalAxes(line.Start, u, v, out var frame))
            return false;
        strip = new(frame, width);
        return true;
    }

    /// <summary>Creates a cylindrical strip when the arc axis and sweep are exactly parallel.</summary>
    /// <param name="start">The start point of the arc.</param>
    /// <param name="center">The center of the arc.</param>
    /// <param name="axis">The oriented axis of the arc.</param>
    /// <param name="angleRadians">The signed, nonzero turn about the axis, with magnitude at most one turn within 1e-12.</param>
    /// <param name="direction">The sweep direction, in either sense of the same axis.</param>
    /// <param name="strip">The cylindrical chart and the side facing the cut, on success.</param>
    public static bool TryCreateArcStrip(Point3d start, Point3d center, Vector3d axis, double angleRadians,
        Vector3d direction, out SweptArcStrip3d strip)
    {
        strip = default;
        if (!TryReadArc(start, center, axis, angleRadians, out var unitAxis, out var x, out var radius) ||
            !direction.TryUnitize(out var sweep) || unitAxis.Cross(sweep) != default)
            return false;
        strip = new(center, x, unitAxis.Cross(x), radius, new(0, angleRadians),
            sweep.Dot(unitAxis) * Math.Sign(angleRadians) > 0);
        return true;
    }

    /// <summary>Converts a directed arc to rational quadratic Bézier curves in traversal order.</summary>
    /// <param name="start">The start point of the arc.</param>
    /// <param name="center">The center of the arc.</param>
    /// <param name="axis">The oriented axis, perpendicular to the start radius.</param>
    /// <param name="angleRadians">The signed, nonzero turn about the axis, with magnitude at most one turn within 1e-12.</param>
    /// <param name="pieces">The pieces, each on [0, 1] and covering at most a quarter turn within the splitting tolerance.</param>
    public static bool TryCreateArcBezierPieces(Point3d start, Point3d center, Vector3d axis, double angleRadians,
        out HomogeneousBSplineCurve[] pieces)
    {
        pieces = [];
        if (!TryReadArc(start, center, axis, angleRadians, out var unitAxis, out var x, out var radius))
            return false;
        var y = unitAxis.Cross(x);
        var count = Math.Max(1, (int)Math.Ceiling(Math.Abs(angleRadians) / (Math.PI / 2) - GeometricTolerance));
        var half = angleRadians / (2 * count);
        var middleWeight = Math.Cos(half);
        var result = new HomogeneousBSplineCurve[count];
        Span<HomogeneousPoint3d> controls = stackalloc HomogeneousPoint3d[3];
        var angle = 0d;
        for (var i = 0; i < count; i++)
        {
            controls[0] = WeightedPoint(angle, radius, 1);
            controls[1] = WeightedPoint(angle + half, radius / middleWeight, middleWeight);
            angle += 2 * half;
            controls[2] = WeightedPoint(angle, radius, 1);
            if (!controls[0].Numerator.IsFinite || !controls[1].Numerator.IsFinite || !controls[2].Numerator.IsFinite)
                return false;
            result[i] = new(2, controls, [0, 0, 0, 1, 1, 1]);
        }
        pieces = result;
        return true;

        HomogeneousPoint3d WeightedPoint(double parameter, double length, double weight)
        {
            var (sin, cos) = Math.SinCos(parameter);
            var point = center.Along(x.Scale(cos).Add(y.Scale(sin)), length);
            return new(point.OffsetFrom(default).Scale(weight), weight);
        }
    }

    /// <summary>Sweeps a rational Bézier curve far enough along the direction to span the bounding box.</summary>
    /// <param name="controls">Two or more finite homogeneous Bézier controls with positive weights.</param>
    /// <param name="direction">The sweep direction, normalized by the operation.</param>
    /// <param name="bounds">The valid bounded box to cover.</param>
    /// <param name="surface">The exact surface on success. U runs along the sweep and V along the curve, both on [0, 1].</param>
    public static bool TryCreateBezierSheet(ReadOnlySpan<HomogeneousPoint3d> controls, Vector3d direction, Bounds3d bounds,
        [NotNullWhen(true)] out HomogeneousBSplineSurface? surface)
    {
        surface = null;
        if (controls.Length < 2 || controls.Length > Array.MaxLength / 2 ||
            !direction.TryUnitize(out var unit) || !bounds.IsValid || !bounds.IsBounded)
            return false;
        var points = new Point3d[controls.Length];
        var size = 0d;
        var width = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            if (!(controls[i].Weight > 0) || !controls[i].TryGetCartesianPoint(out points[i]))
                return false;
            var delta = points[i].OffsetFrom(points[0]);
            size = Math.Max(size, delta.Length);
            width = Math.Max(width, delta.Cross(unit).Length);
        }
        if (!(width > GeometricTolerance * (1 + size)))
            return false;
        var (min, max) = (bounds.Min, bounds.Max);
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < 8; i++)
        {
            var corner = new Point3d((i & 1) == 0 ? min.X : max.X, (i & 2) == 0 ? min.Y : max.Y,
                (i & 4) == 0 ? min.Z : max.Z);
            foreach (var point in points)
            {
                var height = corner.OffsetFrom(point).Dot(unit);
                low = Math.Min(low, height);
                high = Math.Max(high, height);
            }
        }
        if (!(low < high && double.IsFinite(low) && double.IsFinite(high)))
            return false;
        var net = new HomogeneousPoint3d[2 * controls.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var weight = controls[i].Weight;
            var lower = points[i].Along(unit, low).OffsetFrom(default).Scale(weight);
            var upper = points[i].Along(unit, high).OffsetFrom(default).Scale(weight);
            if (!lower.IsFinite || !upper.IsFinite)
                return false;
            net[i] = new(lower, weight);
            net[controls.Length + i] = new(upper, weight);
        }
        var knots = new double[net.Length];
        knots.AsSpan(controls.Length).Fill(1);
        surface = new(1, controls.Length - 1, net, [0, 0, 1, 1], knots);
        return true;
    }

    /// <summary>Returns the box diagonal plus the distance from the curve endpoint to the box center.</summary>
    public static double GetExtensionReach(Bounds3d bounds, Point3d endpoint) =>
        bounds.Size.Length + endpoint.OffsetFrom(bounds.Min.Midpoint(bounds.Max)).Length;

    /// <summary>Extends a point by a signed distance along a nonzero tangent.</summary>
    public static bool TryExtend(Point3d endpoint, Vector3d tangent, double distance, out Point3d extended)
    {
        extended = default;
        if (!tangent.TryUnitize(out var unit))
            return false;
        var point = endpoint.Along(unit, distance);
        if (!point.IsFinite)
            return false;
        extended = point;
        return true;
    }

    /// <summary>Extends an endpoint along its tangent by the distance measured perpendicular to the sweep.</summary>
    public static bool TryExtendAcrossSweep(Point3d endpoint, Vector3d tangent, Vector3d direction, double distance,
        out Point3d extended)
    {
        extended = default;
        if (!tangent.TryUnitize(out var unit) || !direction.TryUnitize(out var sweep))
            return false;
        var sine = unit.Cross(sweep).Length;
        return sine > GeometricTolerance && TryExtend(endpoint, unit, distance / sine, out extended);
    }

    /// <summary>Tests endpoints for closure with a tolerance of 1e-9 times one plus the distance of the start from the origin.</summary>
    public static bool IsClosed(Point3d start, Point3d end) =>
        end.OffsetFrom(start).Length <= GeometricTolerance * (1 + start.OffsetFrom(default).Length);

    private static bool TryReadArc(Point3d start, Point3d center, Vector3d axis, double angle, out Vector3d unitAxis,
        out Vector3d x, out double radius)
    {
        x = default;
        radius = default;
        return axis.TryUnitize(out unitAxis) && angle != 0 && Math.Abs(angle) <= Math.Tau + 1e-12 &&
            start.OffsetFrom(center).TryGetLengthAndDirection(out radius, out x) && double.IsFinite(radius);
    }
}
