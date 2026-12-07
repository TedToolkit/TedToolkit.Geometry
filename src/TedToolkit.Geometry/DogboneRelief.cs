// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge_relief and its wedge and end-face construction in SolidCore's dogbone.rs.

namespace TedToolkit.Geometry;

/// <summary>Specifies where the cutter circle sits in an inside corner.</summary>
public abstract record DogboneStyle
{
    private DogboneStyle() { }

    /// <summary>Places the circle on the bisector, passing through the sharp corner.</summary>
    public sealed record Normal : DogboneStyle;

    /// <summary>Places the circle on the bisector, leaving an additional gap to the corner.</summary>
    /// <param name="Gap">The finite nonnegative distance to stop short of the corner.</param>
    public sealed record Minimal(double Gap) : DogboneStyle;

    /// <summary>Places the circle along one wall, passing through the corner.</summary>
    /// <param name="UseShorterWall">Whether to choose the shorter wall instead of the longer wall.</param>
    public sealed record TBone(bool UseShorterWall = false) : DogboneStyle;
}

/// <summary>The cutter geometry and the angular scope for a dogbone relief.</summary>
/// <param name="Radius">The finite positive radius of the cutter.</param>
/// <param name="Style">The position of the cutter relative to the two walls.</param>
/// <param name="MaximumAngleRadians">The largest void angle accepted, in radians.</param>
public sealed record DogboneOptions(double Radius, DogboneStyle Style, double MaximumAngleRadians = Math.PI / 2);

/// <summary>A planar wall incident to the chosen directed edge.</summary>
/// <param name="OutwardNormal">A finite, nonzero outward normal of the wall.</param>
/// <param name="IsLeft">Whether looking from the outward side, the wall lies to the left of the directed edge.</param>
/// <param name="Length">The longest adjacent straight edge on that wall, or zero.</param>
public readonly record struct DogboneWall(Vector3d OutwardNormal, bool IsLeft, double Length);

/// <summary>A cylindrical cutter defined by its base center, unit axis, radius and height.</summary>
/// <param name="Base">The center of the base circle.</param>
/// <param name="Axis">The unit direction from base to top.</param>
/// <param name="Radius">The cutter radius.</param>
/// <param name="Height">The length along the cylinder axis.</param>
public readonly record struct DogboneCylinder(Point3d Base, Vector3d Axis, double Radius, double Height);

/// <summary>Identifies why the edge receives a relief or is skipped.</summary>
public enum DogboneReliefKind
{
    /// <summary>The nominated faces continue smoothly across the edge.</summary>
    Smooth,
    /// <summary>The edge is a convex corner.</summary>
    Convex,
    /// <summary>The inside corner exceeds the allowed void angle.</summary>
    TooOpen,
    /// <summary>The cutter does not enter either wall.</summary>
    Unreached,
    /// <summary>A blind end leaves too little edge for the cutter.</summary>
    Overhang,
    /// <summary>An open end would require excessive extension.</summary>
    TooLong,
    /// <summary>A bounded cylindrical relief is available.</summary>
    Relief,
}

/// <summary>The relief decision for a straight edge and its cylinder if one can be placed.</summary>
/// <param name="Kind">The geometric decision.</param>
/// <param name="Cylinder">The cutter cylinder for a successful relief.</param>
public readonly record struct DogboneReliefResult(DogboneReliefKind Kind, DogboneCylinder? Cylinder = null);

/// <summary>Constructs dogbone reliefs for straight edges between oriented planar walls.</summary>
public static class DogboneReliefs
{
    private const double MaximumSize = 1e6;
    private const double Straight = 1e-9;
    private const double AngleSlack = 1e-6;

    /// <summary>Constructs the relief cylinder for a single directed edge.</summary>
    /// <param name="start">The edge's finite starting point.</param>
    /// <param name="end">The edge's distinct finite endpoint.</param>
    /// <param name="first">One wall with its orientation relative to the edge.</param>
    /// <param name="second">The other wall with its orientation relative to the edge.</param>
    /// <param name="options">The cutter size, style and angular limit.</param>
    /// <param name="startFaces">The other outward normals at the start. A null entry denotes a nonplanar face.</param>
    /// <param name="endFaces">The other outward normals at the end. A null entry denotes a nonplanar face.</param>
    /// <returns>The cutter or a reason the geometry does not admit a relief.</returns>
    /// <exception cref="ArgumentNullException">The options or style is null.</exception>
    /// <exception cref="ArgumentException">The edge, a normal, a wall length or the options are invalid.</exception>
    /// <exception cref="ArithmeticException">The resulting cylinder cannot be represented.</exception>
    public static DogboneReliefResult Plan(Point3d start, Point3d end, DogboneWall first, DogboneWall second,
        DogboneOptions options, ReadOnlySpan<Vector3d?> startFaces = default, ReadOnlySpan<Vector3d?> endFaces = default)
    {
        var gap = ValidateOptions(options);
        if (!(first.Length >= 0 && double.IsFinite(first.Length) && second.Length >= 0 && double.IsFinite(second.Length)))
            throw new ArgumentException("The wall lengths must be finite and nonnegative.");
        if (!start.IsFinite || !end.IsFinite || !end.OffsetFrom(start).TryGetLengthAndDirection(out var length, out var axis))
            throw new ArgumentException("The edge requires distinct finite endpoints.");

        var normalA = ReadDirection(first.OutwardNormal);
        var normalB = ReadDirection(second.OutwardNormal);
        var a = ReadDirection(first.IsLeft ? normalA.Cross(axis) : axis.Cross(normalA));
        var b = ReadDirection(second.IsLeft ? normalB.Cross(axis) : axis.Cross(normalB));
        var side = a.Dot(normalB);
        if (Math.Abs(side) <= Straight)
            return new(DogboneReliefKind.Smooth);
        if (side < 0)
            return new(DogboneReliefKind.Convex);

        var radius = options.Radius;
        var backwards = axis.Scale(-1);
        var reach = 2 * radius + gap;
        var startExtension = GetOpenExtension(backwards, startFaces, radius, reach);
        var endExtension = GetOpenExtension(axis, endFaces, radius, reach);
        if (startExtension > MaximumSize || endExtension > MaximumSize)
            return new(DogboneReliefKind.TooLong);
        var angle = Math.Atan2(a.Cross(b).Length, a.Dot(b));
        if (angle > options.MaximumAngleRadians + AngleSlack)
            return new(DogboneReliefKind.TooOpen);

        Vector3d center;
        if (options.Style is DogboneStyle.TBone chosen)
        {
            var equal = Math.Abs(first.Length - second.Length) <= 1e-9 * Math.Max(first.Length, second.Length);
            var firstIsLonger = equal ? a.Cross(b).Dot(CanonicalAxis(axis)) > 0 : first.Length > second.Length;
            center = (firstIsLonger != chosen.UseShorterWall ? a : b).Scale(radius);
        }
        else
        {
            center = ReadDirection(a.Add(b)).Scale(radius + gap);
        }
        if (!BitesWall(center, a, radius) && !BitesWall(center, b, radius))
            return new(DogboneReliefKind.Unreached);

        var pullStart = startExtension == 0 ? GetBlindPullback(backwards, startFaces, center, radius) : 0;
        var pullEnd = endExtension == 0 ? GetBlindPullback(axis, endFaces, center, radius) : 0;
        var height = length + startExtension + endExtension - pullStart - pullEnd;
        if (height <= Brep.DefaultTolerance)
            return new(DogboneReliefKind.Overhang);
        var basePoint = start.Along(center, 1).Along(axis, pullStart - startExtension);
        if (!basePoint.IsFinite || !double.IsFinite(height))
            throw new ArithmeticException("The relief cylinder exceeds double precision.");
        return new(DogboneReliefKind.Relief, new DogboneCylinder(basePoint, axis, radius, height));
    }

    internal static double ValidateOptions(DogboneOptions options)
    {
        ArgumentNullException.ThrowIfNull(options);
        ArgumentNullException.ThrowIfNull(options.Style);
        var gap = options.Style is DogboneStyle.Minimal minimal ? minimal.Gap : 0;
        if (!(options.Radius > 0 && options.Radius <= MaximumSize && gap >= 0 && gap <= MaximumSize &&
              options.MaximumAngleRadians > 0 && options.MaximumAngleRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(options));
        return gap;
    }

    private static double GetOpenExtension(Vector3d direction, ReadOnlySpan<Vector3d?> faces, double radius, double reach)
    {
        if (faces.IsEmpty)
            return 0;
        var steepest = 0d;
        foreach (var face in faces)
        {
            if (face is not { } outward)
                return 0;
            var normal = ReadDirection(outward);
            var rise = direction.Dot(normal);
            if (rise <= Straight)
                return 0;
            var slope = normal.Subtract(direction.Scale(rise)).Length / rise;
            steepest = Math.Max(steepest, slope);
        }
        return radius + reach * steepest;
    }

    private static double GetBlindPullback(Vector3d direction, ReadOnlySpan<Vector3d?> faces, Vector3d center, double radius)
    {
        var distance = 0d;
        foreach (var face in faces)
        {
            if (face is not { } outward)
                continue;
            var normal = ReadDirection(outward);
            var rise = direction.Dot(normal);
            if (rise >= -Straight)
                continue;
            var tilt = normal.Subtract(direction.Scale(rise));
            var lift = radius * tilt.Length - tilt.Dot(center);
            distance = Math.Max(distance, Math.Max(0, lift) / -rise);
        }
        return distance;
    }

    private static bool BitesWall(Vector3d center, Vector3d wall, double radius)
    {
        var along = center.Dot(wall);
        var discriminant = along * along - (center.LengthSquared - radius * radius);
        if (discriminant < 0)
            return false;
        var half = Math.Sqrt(discriminant);
        var length = Math.Max(0, along + half) - Math.Max(0, along - half);
        return length > Math.Sqrt(8 * radius * 1e-12);
    }

    private static Vector3d CanonicalAxis(Vector3d axis)
    {
        var leading = axis.X;
        if (Math.Abs(axis.Y) > Math.Abs(leading))
            leading = axis.Y;
        if (Math.Abs(axis.Z) > Math.Abs(leading))
            leading = axis.Z;
        return leading < 0 ? axis.Scale(-1) : axis;
    }

    private static Vector3d ReadDirection(Vector3d vector) =>
        vector.TryNormalizeDirection(out var direction) ? direction : throw new ArgumentException("A face direction is zero or nonfinite.");
}
