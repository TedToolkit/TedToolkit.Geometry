// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/mid_joint.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An ellipse represented by its center and two conjugate semiaxis vectors.</summary>
public readonly record struct MidJointEllipse(Point3d Center, Vector3d Major, Vector3d Minor);

/// <summary>The bounded set of analytic curves in a plane-cylinder section.</summary>
public abstract record MidJointCylinderSection
{
    /// <summary>The directed lines of an axial section. A tangent section has one line.</summary>
    public sealed record Lines(ImmutableArray<Line3d> Curves) : MidJointCylinderSection;

    /// <summary>A circular or elliptical section across the axis.</summary>
    /// <param name="Curve">The exact section.</param>
    /// <param name="IsSquare">Whether a circular rim normal to the cylinder axis stays within the linear tolerance.</param>
    /// <param name="IsTilted">Whether the plane normal has a resolvable tilt relative to the cylinder axis.</param>
    public sealed record Ellipse(MidJointEllipse Curve, bool IsSquare, bool IsTilted) : MidJointCylinderSection;
}

/// <summary>The linear zone and angular tolerance of a spatial mid-sheet joint.</summary>
public readonly record struct MidJointTolerances
{
    /// <summary>Creates tolerances with a finite nonnegative zone and an angle between zero and a right angle.</summary>
    public MidJointTolerances(double linear, double angularRadians)
    {
        if (!(linear >= 0 && double.IsFinite(linear)))
            throw new ArgumentOutOfRangeException(nameof(linear));
        if (!(angularRadians >= 0 && angularRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angularRadians));
        Linear = linear;
        AngularRadians = angularRadians;
    }

    /// <summary>The pinned defaults of 10⁻⁵ model units and half a degree.</summary>
    public static MidJointTolerances Default => new(1e-5, Math.PI / 360);

    /// <summary>The distance within which points and edges meet.</summary>
    public double Linear { get; }

    /// <summary>The maximum angle between directions treated as parallel.</summary>
    public double AngularRadians { get; }
}

/// <summary>Constructs the analytic geometry where mid-sheets meet.</summary>
public static partial class MidJointGeometry3d
{
    /// <summary>The maximum number of corners accepted when moving a polygon edge.</summary>
    public const int MaximumCorners = 100_000;

    /// <summary>Returns the directed line through both planes, with its origin nearest the world origin.</summary>
    /// <returns>Null when the planes are parallel within the angular tolerance or the line cannot be placed within the zone tolerance.</returns>
    /// <exception cref="ArgumentException">A plane has a nonfinite point or an unresolved normal.</exception>
    public static Line3d? IntersectPlanes(Plane3d first, Plane3d second, MidJointTolerances? tolerances = null)
    {
        var options = tolerances ?? MidJointTolerances.Default;
        var a = UnitNormal(first);
        var b = UnitNormal(second);
        var along = a.Cross(b);
        var squared = along.LengthSquared;
        var sine = Math.Sin(options.AngularRadians);
        if (squared <= sine * sine || !along.TryUnitize(out var direction))
            return null;

        // The cross product retains its magnitude when the dot product rounds to one.
        var da = first.Origin.OffsetFrom(default).Dot(a);
        var db = second.Origin.OffsetFrom(default).Dot(b);
        var origin = b.Cross(along).Scale(da).Add(along.Cross(a).Scale(db)).Scale(1 / squared).AsPoint();
        return Math.Abs(origin.OffsetFrom(first.Origin).Dot(a)) <= options.Linear &&
            Math.Abs(origin.OffsetFrom(second.Origin).Dot(b)) <= options.Linear ? new(origin, direction) : null;
    }

    /// <summary>Moves one polygon edge onto a parallel line and intersects the line with the two neighboring edges.</summary>
    /// <returns>The corners in their original order, or null when an angular test prevents the move.</returns>
    /// <exception cref="ArgumentException">The polygon or line is invalid, or the line misses the polygon's plane.</exception>
    public static ImmutableArray<Point3d>? MoveEdgeOntoLine(ReadOnlySpan<Point3d> polygon, int edge, Line3d line,
        MidJointTolerances? tolerances = null)
    {
        if (polygon.Length is < 3 or > MaximumCorners || (uint)edge >= (uint)polygon.Length || !line.Origin.IsFinite)
            throw new ArgumentException("The polygon, edge index or line origin is invalid.");
        foreach (var corner in polygon)
            if (!corner.IsFinite)
                throw new ArgumentException("The polygon corners must be finite.", nameof(polygon));
        var options = tolerances ?? MidJointTolerances.Default;
        var sine = Math.Sin(options.AngularRadians);
        var along = Unit(line.Direction);
        var next = (edge + 1) % polygon.Length;
        var a = polygon[edge];
        var b = polygon[next];
        if (Unit(b.OffsetFrom(a)).Cross(along).Length > sine)
            return null;

        var previous = polygon[(edge + polygon.Length - 1) % polygon.Length];
        var after = polygon[(next + 1) % polygon.Length];
        var target = new Line3d(line.Origin, along);
        var first = CrossLines(new(previous, Unit(a.OffsetFrom(previous))), target, sine, options.Linear);
        if (first is null)
            return null;
        var second = CrossLines(new(b, Unit(after.OffsetFrom(b))), target, sine, options.Linear);
        if (second is null)
            return null;
        var moved = polygon.ToArray();
        moved[edge] = first.Value;
        moved[next] = second.Value;
        return ImmutableArray.Create(moved);
    }

    /// <summary>Intersects an infinite circular cylinder with a plane.</summary>
    /// <returns>An axial pair of lines, a tangent line, an exact ellipse, or null when the plane clears the cylinder.</returns>
    /// <exception cref="ArgumentException">A plane, axis or radius is invalid, or the section cannot be placed at this precision.</exception>
    public static MidJointCylinderSection? IntersectCylinder(Plane3d plane, Line3d axis, double radius,
        MidJointTolerances? tolerances = null)
    {
        CheckCylinder(axis, radius);
        var n = UnitNormal(plane);
        var a = Unit(axis.Direction);
        var cosine = a.Dot(n);
        var zone = (tolerances ?? MidJointTolerances.Default).Linear;
        if (Math.Abs(cosine) <= Line3d.EffectiveZero)
            return AxialSection(plane.Origin, axis.Origin, a, n, cosine, radius, zone);

        var travel = plane.Origin.OffsetFrom(axis.Origin).Dot(n) / cosine;
        var center = axis.Origin.Along(a, travel);
        var across = a.Cross(n);
        var tilted = across.TryUnitize(out var minor);
        if (!tilted)
            minor = Unit(n.Cross(Math.Abs(n.X) < .9 ? new(1, 0, 0) : new(0, 1, 0)));
        var major = n.Cross(minor).Scale(tilted ? radius / Math.Abs(cosine) : radius);
        if (!center.IsFinite || !major.IsFinite || !(Math.Abs(center.OffsetFrom(plane.Origin).Dot(n)) <= zone))
            throw new ArgumentException("The ellipse cannot be placed within the plane at this precision.");
        var spread = tilted ? radius * (across.Length / Math.Abs(cosine)) : 0;
        return new MidJointCylinderSection.Ellipse(new(center, major, minor.Scale(radius)), spread <= zone, tilted);
    }

    /// <summary>Reads the ellipse along the frame's two axes as four counterclockwise rational quadratic quarters.</summary>
    /// <exception cref="ArgumentException">The projection is nonfinite, edge-on, or loses area at the scale of its coordinates.</exception>
    public static ImmutableArray<ProfileConic> ReadEllipse(Frame3d frame, MidJointEllipse ellipse) =>
        ReadEllipse(frame.Origin, frame.XAxis, frame.YAxis, ellipse);

    internal static ImmutableArray<ProfileConic> ReadEllipse(Point3d origin, Vector3d x, Vector3d y, MidJointEllipse ellipse)
    {
        if (!ellipse.Major.IsFinite || !ellipse.Minor.IsFinite ||
            !MidSheetGeometry3d.TryReadInFrame(origin, x, y, ellipse.Center, out var center))
            throw new ArgumentException("The ellipse and frame must be finite.");
        var u = new Vector2d(ellipse.Major.Dot(x), ellipse.Major.Dot(y));
        var v = new Vector2d(ellipse.Minor.Dot(x), ellipse.Minor.Dot(y));
        var turn = u.Cross(v);
        var size = Math.Max(Math.Abs(u.X) + Math.Abs(u.Y), Math.Abs(v.X) + Math.Abs(v.Y));
        if (!double.IsFinite(turn) || Math.Abs(turn) <= size * size * 1e-12)
            throw new ArgumentException("The ellipse is edge-on to the frame.");
        if (turn < 0)
            v = -v;

        Point2d At(double s, double t) => center.Along(u, s).Along(v, t);
        var e0 = At(1, 0);
        var e1 = At(0, 1);
        var e2 = At(-1, 0);
        var e3 = At(0, -1);
        var placed = (.5 * e0.OffsetFrom(e2)).Cross(.5 * e1.OffsetFrom(e3));
        var expected = Math.Abs(turn);
        if (!double.IsFinite(placed) || Math.Abs(placed - expected) > expected * 1e-6)
            throw new ArgumentException("The ellipse loses area when placed in the frame.");
        const double weight = .7071067811865475244;
        return [new(e0, At(1, 1), e1, weight), new(e1, At(-1, 1), e2, weight),
            new(e2, At(-1, -1), e3, weight), new(e3, At(1, -1), e0, weight)];
    }

    /// <summary>Measures the signed travel from a point to the plane along the given direction.</summary>
    /// <returns>Null when the direction runs along the plane within the angular tolerance.</returns>
    /// <exception cref="ArgumentException">An input or the distance cannot be represented as finite geometry.</exception>
    public static double? DistanceAlongAxisToPlane(Plane3d plane, Point3d point, Vector3d axis, MidJointTolerances? tolerances = null)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        var normal = UnitNormal(plane);
        var cosine = Unit(axis).Dot(normal);
        if (Math.Abs(cosine) <= Math.Sin((tolerances ?? MidJointTolerances.Default).AngularRadians))
            return null;
        var distance = plane.Origin.OffsetFrom(point).Dot(normal) / cosine;
        return double.IsFinite(distance) ? distance : throw new ArgumentException("The axial travel is not finite.");
    }

    /// <summary>Returns the farthest distance of a whole circle from a plane.</summary>
    /// <exception cref="ArgumentException">An input is invalid or the distance exceeds the finite range.</exception>
    public static double GetCirclePlaneDeviation(Plane3d plane, Point3d center, Vector3d x, Vector3d y, double radius)
    {
        if (!(center.IsFinite && x.IsFinite && y.IsFinite && radius >= 0 && double.IsFinite(radius)))
            throw new ArgumentException("The circle must be finite with a nonnegative radius.");
        var normal = UnitNormal(plane);
        var circleNormal = Unit(x.Cross(y));
        var distance = Math.Abs(center.OffsetFrom(plane.Origin).Dot(normal)) + radius * normal.Cross(circleNormal).Length;
        return double.IsFinite(distance) ? distance : throw new ArgumentException("The circle's plane deviation is not finite.");
    }

    /// <summary>Tests whether the whole circle stays within a finite nonnegative distance of the plane.</summary>
    /// <inheritdoc cref="GetCirclePlaneDeviation" path="/exception"/>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public static bool IsCircleOnPlane(Plane3d plane, Point3d center, Vector3d x, Vector3d y, double radius, double tolerance)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return GetCirclePlaneDeviation(plane, center, x, y, radius) <= tolerance;
    }

    /// <summary>Moves a point to the cylinder along its radial direction while keeping its axial position.</summary>
    /// <exception cref="ArgumentException">An input is invalid, the point lies on the axis, or the moved point is not finite.</exception>
    public static Point3d ProjectRadiallyToCylinder(Line3d axis, double radius, Point3d point)
    {
        CheckCylinder(axis, radius);
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        var a = Unit(axis.Direction);
        var rel = point.OffsetFrom(axis.Origin);
        var radial = rel.Subtract(a.Scale(rel.Dot(a)));
        var moved = point.Along(Unit(radial), radius - radial.Length);
        return moved.IsFinite ? moved : throw new ArgumentException("The moved point is not finite.");
    }

    private static MidJointCylinderSection? AxialSection(Point3d origin, Point3d axisPoint, Vector3d axis,
        Vector3d normal, double cosine, double radius, double zone)
    {
        var along = Unit(axis.Subtract(normal.Scale(cosine)));
        var across = Unit(along.Cross(normal));
        var d = axisPoint.OffsetFrom(origin).Dot(normal);
        if (Math.Abs(d) > radius + zone)
            return null;
        var foot = axisPoint.Along(normal, -d);
        if (!foot.IsFinite)
            throw new ArgumentException("The axial section cannot be placed at finite coordinates.");
        if (Math.Abs(d) >= radius - zone)
            return new MidJointCylinderSection.Lines([new(foot, along)]);
        var q = d / radius;
        var half = radius * Math.Sqrt((1 - q) * (1 + q));
        var first = foot.Along(across, half);
        var second = foot.Along(across, -half);
        if (!first.IsFinite || !second.IsFinite)
            throw new ArgumentException("The axial section cannot be placed at finite coordinates.");
        return new MidJointCylinderSection.Lines([new(first, along), new(second, along)]);
    }

    private static Point3d? CrossLines(Line3d first, Line3d second, double sine, double zone)
    {
        var n = first.Direction.Cross(second.Direction);
        var squared = n.LengthSquared;
        if (squared <= sine * sine)
            return null;
        var offset = second.Origin.OffsetFrom(first.Origin);
        var a = first.Evaluate(offset.Cross(second.Direction).Dot(n) / squared);
        var b = second.Evaluate(offset.Cross(first.Direction).Dot(n) / squared);
        return a.IsFinite && b.IsFinite && a.OffsetFrom(b).Length <= zone ? a
            : throw new ArgumentException("The line does not meet the edge within the polygon's plane.");
    }

    private static Vector3d UnitNormal(Plane3d plane) => plane.Origin.IsFinite ? Unit(plane.Normal)
        : throw new ArgumentException("The plane origin must be finite.", nameof(plane));

    private static Vector3d Unit(Vector3d direction) => direction.TryUnitize(out var unit) ? unit
        : throw new ArgumentException("The direction must have finite, resolvable length.");

    private static void CheckCylinder(Line3d axis, double radius)
    {
        if (!(axis.Origin.IsFinite && radius > 0 && double.IsFinite(radius)))
            throw new ArgumentException("The cylinder requires a finite axis origin and a positive finite radius.");
    }
}
