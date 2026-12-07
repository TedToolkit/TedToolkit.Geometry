// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts circular source-curve sampling in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A two-dimensional frame for sampling circles and circular arcs in an interchange profile.</summary>
public sealed class FacetCurvePlane2d
{
    private readonly Vector2d _x;
    private readonly Vector2d _y;

    /// <summary>Builds a frame about the origin with a zero-angle axis along the reference direction.</summary>
    /// <param name="origin">The center in source coordinates.</param>
    /// <param name="reference">The zero-angle direction. A degenerate direction falls back to positive X.</param>
    public FacetCurvePlane2d(Point2d origin, Vector2d reference = default)
    {
        Origin = origin;
        var length = reference.Length;
        _x = length > 1e-12 && double.IsFinite(length) ? new(reference.X / length, reference.Y / length) : new(1, 0);
        _y = new(-_x.Y, _x.X);
    }

    /// <summary>The origin of the local plane coordinates.</summary>
    public Point2d Origin { get; }

    /// <summary>Maps local plane coordinates into source coordinates.</summary>
    public Point2d Transform(Point2d local) => Origin.Along(_x, local.X).Along(_y, local.Y);

    /// <summary>Gets a source point's angle in radians from the frame's X axis.</summary>
    public double GetAngle(Point2d point)
    {
        var offset = point.OffsetFrom(Origin);
        return Math.Atan2(offset.Dot(_y), offset.Dot(_x));
    }

    /// <summary>Resolves a trim angle from its parameter or a source point, with the parameter taking precedence.</summary>
    public double? ResolveTrim(double? parameter, Point2d? point) => parameter ?? (point is { } p ? GetAngle(p) : null);

    /// <summary>Samples a directed circular arc including both endpoints.</summary>
    /// <param name="radius">The signed radius in source units.</param>
    /// <param name="from">The starting angle in radians.</param>
    /// <param name="to">The ending angle in radians.</param>
    /// <param name="forward">Whether to advance in the positive angular direction.</param>
    /// <param name="circleSides">The number of chords in a full turn, between 3 and 65,535.</param>
    /// <remarks>Equal angles give a full turn. Nonfinite angles and unsupported sample counts give an empty sequence.</remarks>
    public ImmutableArray<Point2d> SampleArc(double radius, double from, double to, bool forward, int circleSides) =>
        [.. FacetCircularSampling.SampleLocal(radius, from, to, forward, circleSides).Select(Transform)];

    /// <summary>Samples a full circle including its repeated endpoint.</summary>
    public ImmutableArray<Point2d> SampleCircle(double radius, int sides) => SampleArc(radius, 0, Math.Tau, true, sides);
}

/// <summary>A three-dimensional frame for sampling circles in a source plane.</summary>
public sealed class FacetCurvePlane3d
{
    private readonly Vector3d _x;
    private readonly Vector3d _y;

    /// <summary>Builds a plane with a projected zero-angle reference direction.</summary>
    /// <param name="origin">The center in source coordinates.</param>
    /// <param name="normal">The normal, with a positive Z fallback.</param>
    /// <param name="reference">The zero-angle direction, projected into the plane if usable.</param>
    public FacetCurvePlane3d(Point3d origin, Vector3d? normal = null, Vector3d? reference = null)
    {
        Origin = origin;
        var z = normal is { } direction && FacetCircularSampling.Unit(direction) is { } unit ? unit : new Vector3d(0, 0, 1);
        var first = reference is { } v ? FacetCircularSampling.Unit(v) : null;
        _x = FacetCircularSampling.Perpendicular(z, first);
        _y = z.Cross(_x);
    }

    /// <summary>The origin of the local plane coordinates.</summary>
    public Point3d Origin { get; }

    /// <summary>Maps local plane coordinates into source coordinates.</summary>
    public Point3d Transform(Point2d local) => Origin.Along(_x, local.X).Along(_y, local.Y);

    /// <summary>Gets a source point's projected angle in radians from the frame's X axis.</summary>
    public double GetAngle(Point3d point)
    {
        var offset = point.OffsetFrom(Origin);
        return Math.Atan2(offset.Dot(_y), offset.Dot(_x));
    }

    /// <summary>Resolves a trim angle from its parameter or a source point, with the parameter taking precedence.</summary>
    public double? ResolveTrim(double? parameter, Point3d? point) => parameter ?? (point is { } p ? GetAngle(p) : null);

    /// <inheritdoc cref="FacetCurvePlane2d.SampleArc"/>
    public ImmutableArray<Point3d> SampleArc(double radius, double from, double to, bool forward, int circleSides) =>
        [.. FacetCircularSampling.SampleLocal(radius, from, to, forward, circleSides).Select(Transform)];

    /// <summary>Samples a full circle including its repeated endpoint.</summary>
    public ImmutableArray<Point3d> SampleCircle(double radius, int sides) => SampleArc(radius, 0, Math.Tau, true, sides);
}

/// <summary>Samples a directed arc through an ordered triple of source points.</summary>
public static class FacetCircularSampling
{
    /// <summary>Samples a planar arc from the first to the last point through the middle one.</summary>
    /// <remarks>A collinear triple remains a three-point polyline.</remarks>
    public static ImmutableArray<Point2d> ArcThrough(Point2d first, Point2d middle, Point2d last, int circleSides)
    {
        var ab = middle.OffsetFrom(first);
        var ac = last.OffsetFrom(first);
        var determinant = 2 * ab.Cross(ac);
        if (!double.IsFinite(determinant) || Math.Abs(determinant) < 1e-12)
            return [first, middle, last];
        var ab2 = ab.LengthSquared;
        var ac2 = ac.LengthSquared;
        var center = new Point2d(first.X + (ac.Y * ab2 - ab.Y * ac2) / determinant,
            first.Y + (ab.X * ac2 - ac.X * ab2) / determinant);
        if (!center.IsFinite)
            return [first, middle, last];
        var plane = new FacetCurvePlane2d(center);
        var points = plane.SampleArc(first.DistanceTo(center), plane.GetAngle(first), plane.GetAngle(last),
            ab.Cross(last.OffsetFrom(middle)) > 0, circleSides);
        return points.IsEmpty ? points : points.SetItem(0, first).SetItem(points.Length - 1, last);
    }

    /// <summary>Samples a spatial arc in the plane through its ordered points.</summary>
    /// <remarks>A degenerate triple remains a three-point polyline.</remarks>
    public static ImmutableArray<Point3d> ArcThrough(Point3d first, Point3d middle, Point3d last, int circleSides)
    {
        var ab = middle.OffsetFrom(first);
        var ac = last.OffsetFrom(first);
        if (Unit(ab) is not { } x || Unit(ab.Cross(ac)) is not { } z)
            return [first, middle, last];
        var y = z.Cross(x);
        var local = ArcThrough(default, new Point2d(ab.Dot(x), ab.Dot(y)), new Point2d(ac.Dot(x), ac.Dot(y)), circleSides);
        ImmutableArray<Point3d> points = [.. local.Select(p => first.Along(x, p.X).Along(y, p.Y))];
        return points.IsEmpty ? points : points.SetItem(points.Length - 1, last);
    }

    internal static Point2d[] SampleLocal(double radius, double from, double to, bool forward, int sides)
    {
        if (forward && to <= from)
            to += Math.Tau;
        else if (!forward && to >= from)
            to -= Math.Tau;
        var span = to - from;
        if (!double.IsFinite(from) || !double.IsFinite(span) || sides < 3 || sides > ushort.MaxValue)
            return [];
        to = from + Math.CopySign(Math.Min(Math.Abs(span), Math.Tau), span);
        span = to - from;
        var step = Math.Tau / sides;
        var count = Math.Clamp(int.CreateSaturating(Math.Ceiling(Math.Abs(span) / step - 1e-9)), 2, sides);
        var points = new Point2d[count + 1];
        for (var i = 0; i < points.Length; i++)
        {
            var t = from + span * i / count;
            var (sin, cos) = Math.SinCos(t);
            points[i] = new(radius * cos, radius * sin);
        }
        return points;
    }

    internal static Vector3d Perpendicular(Vector3d normal, Vector3d? reference, double minimum = 1e-12)
    {
        if (reference is { } preferred && Square(preferred) is { } first)
            return first;
        var x = new Vector3d(1, 0, 0);
        return Square(x) ?? Square(new(0, 1, 0)) ?? x;

        Vector3d? Square(Vector3d v) => Unit(v.Subtract(normal.Scale(v.Dot(normal))), minimum);
    }

    internal static Vector3d? Unit(Vector3d direction, double minimum = 1e-12)
    {
        var length = Math.Sqrt(direction.LengthSquared);
        return length > minimum && double.IsFinite(length) ? direction.Divide(length) : null;
    }
}
