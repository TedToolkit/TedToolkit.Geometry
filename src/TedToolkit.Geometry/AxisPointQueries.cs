// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/axial_section.rs::spread_about_axis and points_round_axis.

namespace TedToolkit.Geometry;

/// <summary>Describes the spread of point and normal samples about an axis.</summary>
/// <param name="MinimumRadius">The least point-to-axis distance in model units.</param>
/// <param name="MaximumRadius">The greatest point-to-axis distance in model units.</param>
/// <param name="MaximumAngularGap">The largest gap between successive sample directions in radians, including the wraparound gap.</param>
/// <param name="MaximumNormalLean">The largest absolute dot product of a unit sample normal with the unit axis direction, or zero without usable normals.</param>
public readonly record struct AxisPointSpread(double MinimumRadius, double MaximumRadius, double MaximumAngularGap,
    double MaximumNormalLean);

/// <summary>Generates and measures samples around a spatial axis.</summary>
public static class AxisPointQueries
{
    /// <summary>Measures the radial and angular spread of points and the axial lean of normals.</summary>
    /// <param name="axis">An axis with finite coordinates and a direction at least 1e-12 long.</param>
    /// <param name="points">A nonempty set of finite points.</param>
    /// <param name="normals">A separate set of finite normals of any length. Normals shorter than 1e-12 are skipped.</param>
    /// <param name="spread">The sample measurements on success, otherwise the default value.</param>
    /// <returns>True when the inputs are valid and the point offsets and radial distances are representable.</returns>
    /// <remarks>
    /// A point contributes an angular sample when its radius exceeds 1e-12 times the greater of one and its
    /// distance from the axis origin. The angular gap is a full turn when fewer than two directions contribute.
    /// The normals need no correspondence with the points.
    /// </remarks>
    public static bool TryGetSpreadAboutAxis(Line3d axis, ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> normals,
        out AxisPointSpread spread)
    {
        spread = default;
        if (points.IsEmpty || !TryReadBasis(axis, out var unitAxis, out var across, out var around))
            return false;

        var lean = 0d;
        foreach (var normal in normals)
        {
            if (!normal.IsFinite)
                return false;
            if (normal.TryGetLengthAndDirection(out var normalLength, out var unitNormal) &&
                normalLength >= Line3d.EffectiveZero)
                lean = Math.Max(lean, Math.Abs(unitNormal.Dot(unitAxis)));
        }

        var angles = new double[points.Length];
        var angleCount = 0;
        var near = double.PositiveInfinity;
        var far = 0d;
        var rawAxis = ScaledVector3d.From(axis.Direction);
        var rawLength = rawAxis.Length;
        foreach (var point in points)
        {
            var offset = point.OffsetFrom(axis.Origin);
            if (!offset.IsFinite)
                return false;

            // Keep the authored axis ratios through the cross product, especially for distant axial points.
            var radius = rawAxis.Cross(ScaledVector3d.From(offset)).Length.Divide(rawLength).ToDouble();
            if (!double.IsFinite(radius))
                return false;
            near = Math.Min(near, radius);
            far = Math.Max(far, radius);

            // Compare in the scaled coordinates so a large axial offset cannot overflow its length.
            var scale = offset.MaximumMagnitude;
            if (scale == 0)
                continue;
            var scaled = offset.Divide(scale);
            var angularThreshold = Math.Max(Line3d.EffectiveZero / scale, Line3d.EffectiveZero * scaled.Length);
            if (radius / scale > angularThreshold)
                angles[angleCount++] = Math.Atan2(scaled.Dot(around), scaled.Dot(across));
        }

        var gap = Math.Tau;
        if (angleCount > 1)
        {
            Array.Sort(angles, 0, angleCount);
            gap -= angles[angleCount - 1] - angles[0];
            for (var i = 1; i < angleCount; i++)
                gap = Math.Max(gap, angles[i] - angles[i - 1]);
        }

        spread = new(near, far, gap, Math.Min(1, lean));
        return true;
    }

    /// <summary>Samples equally spaced points around an axis at one axial station.</summary>
    /// <param name="axis">An axis with finite coordinates and a direction at least 1e-12 long.</param>
    /// <param name="level">The signed distance along the unit axis from its origin.</param>
    /// <param name="radius">The finite signed radius. A negative radius starts the samples a half turn later.</param>
    /// <param name="count">The number of points. Zero returns an empty array.</param>
    /// <returns>The samples in positive rotation order about the axis, or null for invalid inputs or unrepresentable coordinates.</returns>
    /// <remarks>The first sample points along the projection of world Y onto the station plane.
    /// When world Y is parallel to the axis within direction roundoff, world Z supplies the reference.</remarks>
    public static Point3d[]? SamplePointsAroundAxis(Line3d axis, double level, double radius, int count)
    {
        if (count < 0 || count > Array.MaxLength || !double.IsFinite(level) || !double.IsFinite(radius) ||
            !TryReadBasis(axis, out var unitAxis, out var across, out var around))
            return null;
        if (count == 0)
            return [];

        var center = axis.Origin.Along(unitAxis, level);
        if (!center.IsFinite)
            return null;
        var points = new Point3d[count];
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / count);
            var radial = across.Scale(radius * cos).Add(around.Scale(radius * sin));
            var point = center.Along(radial, 1);
            if (!point.IsFinite)
                return null;
            points[i] = point;
        }

        return points;
    }

    private static bool TryReadBasis(Line3d axis, out Vector3d unitAxis, out Vector3d across, out Vector3d around)
    {
        unitAxis = across = around = default;
        return axis.Origin.IsFinite && axis.Direction.TryGetLengthAndDirection(out var length, out var direction) &&
            length >= Line3d.EffectiveZero && Frame3d.TryCreateAxes(direction, null, out unitAxis, out across, out around);
    }
}
