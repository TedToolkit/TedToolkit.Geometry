// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Piece from SolidCore's sweep/member.rs.

namespace TedToolkit.Geometry;

/// <summary>A validated straight or circular stock-path piece, with its original endpoints and unit tangents.</summary>
public readonly record struct MemberPathPiece3d
{
    private const double PartsTolerance = 1e-13;

    private MemberPathPiece3d(Point3d start, Point3d end, Vector3d startTangent, Vector3d endTangent, SweepPathSegment segment)
    {
        Start = start;
        End = end;
        StartTangent = startTangent;
        EndTangent = endTangent;
        Segment = segment;
    }

    /// <summary>Gets the stored start point.</summary>
    public Point3d Start { get; }
    /// <summary>Gets the stored end point.</summary>
    public Point3d End { get; }
    /// <summary>Gets the unit starting tangent, along travel.</summary>
    public Vector3d StartTangent { get; }
    /// <summary>Gets the unit ending tangent, along travel.</summary>
    public Vector3d EndTangent { get; }
    /// <summary>Gets the exact sweep segment.</summary>
    public SweepPathSegment Segment { get; }
    /// <summary>Gets the straight length, or null for a bend.</summary>
    public double? LineLength => Segment.Line is not null ? Distance(End, Start) : null;
    internal bool IsValid => Segment.Line is not null || Segment.Rotation is not null;

    /// <summary>Creates a straight member with a length greater than 1e-6 and finite coordinates within ±1e9.</summary>
    public static bool TryCreateLine(Point3d start, Point3d end, out MemberPathPiece3d piece)
    {
        piece = default;
        if (!IsModelPoint(start) || !IsModelPoint(end))
            return false;
        var direction = end.OffsetFrom(start);
        var length = Length(direction);
        if (!(length > MemberPathGeometry3d.MinimumLength && double.IsFinite(length)))
            return false;
        var tangent = direction.Divide(length);
        piece = new(start, end, tangent, tangent, new(new LineSegment3d(start, end)));
        return true;
    }

    /// <summary>Creates the straight member over the two given parameters on its line.</summary>
    /// <remarks>The line parameters zero and one denote the supplied start and end. Reversed intervals reverse traversal.</remarks>
    public static bool TryCreateRetainedLine(LineSegment3d source, double from, double to, out MemberPathPiece3d piece)
    {
        var direction = source.End.OffsetFrom(source.Start);
        return TryCreateLine(source.Start.Along(direction, from), source.Start.Along(direction, to), out piece);
    }

    /// <summary>Creates an open arc with a positive right-handed angle about its supplied axis.</summary>
    /// <remarks>The stored endpoint must agree with the rotated start within the absolute join tolerance of 1e-6.</remarks>
    public static bool TryCreateArc(Point3d start, Point3d end, Point3d center, Vector3d axis, double angleRadians,
        out MemberPathPiece3d piece)
    {
        piece = default;
        if (!IsModelPoint(start) || !IsModelPoint(end) || !IsModelPoint(center) || !TryUnit(axis, out var unit) ||
            angleRadians is not (> MemberPathGeometry3d.MinimumLength and < (Math.Tau - 1e-9)))
            return false;
        var first = start.OffsetFrom(center);
        var last = end.OffsetFrom(center);
        var radius = Length(first);
        const double tolerance = MemberPathGeometry3d.MinimumLength;
        if (!(radius > tolerance && double.IsFinite(radius)) || Math.Abs(Length(last) - radius) > tolerance ||
            Math.Abs(first.Dot(unit)) > tolerance || Math.Abs(last.Dot(unit)) > tolerance ||
            Distance(center.Along(Rotate(first, unit, angleRadians), 1), end) > tolerance ||
            !TryUnit(unit.Cross(first), out var firstTangent) || !TryUnit(unit.Cross(last), out var lastTangent))
            return false;
        piece = new(start, end, firstTangent, lastTangent, new(new SweepPathRotation(start, center, unit, angleRadians)));
        return true;
    }

    /// <summary>Creates the open positive arc of an exact spatial circle between two stored points.</summary>
    /// <remarks>Reversing the supplied unit normal chooses the complementary arc.</remarks>
    public static bool TryCreateSpatialArc(Point3d start, Point3d end, Point3d center, Vector3d normal, double radius,
        out MemberPathPiece3d piece)
    {
        piece = default;
        if (!double.IsFinite(radius) || !normal.IsFinite || Math.Abs(Length(normal) - 1) > 1e-6 ||
            Math.Abs(Distance(start, center) - radius) > 1e-6)
            return false;
        var u = start.OffsetFrom(center);
        var v = end.OffsetFrom(center);
        var angle = Math.Atan2(normal.Dot(u.Cross(v)), u.Dot(v));
        if (angle < 0)
            angle += Math.Tau;
        return TryCreateArc(start, end, center, normal, angle, out piece);
    }

    /// <summary>Places a planar line or signed circular arc in a right-handed frame.</summary>
    /// <returns>Whether a finite, open path piece was produced.</returns>
    public static bool TryCreatePlanar(Frame3d frame, PlanarProfileSegment segment, out MemberPathPiece3d piece)
    {
        piece = default;
        return segment switch
        {
            ProfileLine line => TryCreateLine(frame.EvaluatePlane(line.Start), frame.EvaluatePlane(line.End), out piece),
            ProfileArc arc when double.IsFinite(arc.SweepRadians) =>
                TryCreateArc(frame.EvaluatePlane(arc.Start), frame.EvaluatePlane(arc.End), frame.EvaluatePlane(arc.Center),
                    frame.ZAxis.Scale(Math.Sign(arc.SweepRadians)), Math.Abs(arc.SweepRadians), out piece),
            _ => false,
        };
    }

    /// <summary>Validates supplied bounds, tangents and exact sweep data, retaining their original values on success.</summary>
    public static bool TryFromParts(Point3d start, Point3d end, Vector3d startTangent, Vector3d endTangent, SweepPathSegment segment,
        out MemberPathPiece3d piece)
    {
        piece = default;
        MemberPathPiece3d rebuilt;
        if (segment.Line is { } line)
        {
            if (!TryCreateLine(line.Start, line.End, out rebuilt))
                return false;
        }
        else if (segment.Rotation is { } arc)
        {
            if (!TryCreateArc(arc.Start, end, arc.Center, arc.Axis, arc.AngleRadians, out rebuilt) ||
                rebuilt.Segment.Rotation is not { } rotation || !Near(arc.Axis, rotation.Axis))
                return false;
        }
        else
            return false;
        if (start != rebuilt.Start || end != rebuilt.End ||
            !Near(startTangent, rebuilt.StartTangent) || !Near(endTangent, rebuilt.EndTangent))
            return false;
        piece = new(start, end, startTangent, endTangent, segment);
        return true;
    }

    /// <summary>Reverses the exact segment, swapping the endpoints and reversing the tangents.</summary>
    public MemberPathPiece3d Reverse()
    {
        if (Segment.Line is { } line)
            return new(End, Start, EndTangent.Scale(-1), StartTangent.Scale(-1), new(new LineSegment3d(line.End, line.Start)));
        if (Segment.Rotation is { } arc)
            return new(End, Start, EndTangent.Scale(-1), StartTangent.Scale(-1),
                new(arc with { Start = End, Axis = arc.Axis.Scale(-1) }));
        return default;
    }

    internal static double Distance(Point3d a, Point3d b) => Length(a.OffsetFrom(b));
    internal static double Length(Vector3d value) => Math.Sqrt(value.LengthSquared);

    internal static bool TryUnit(Vector3d value, out Vector3d unit)
    {
        var length = Length(value);
        unit = default;
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = value.Divide(length);
        return true;
    }

    internal static Vector3d Rotate(Vector3d value, Vector3d axis, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return value.Scale(cos).Add(axis.Cross(value).Scale(sin)).Add(axis.Scale(axis.Dot(value) * (1 - cos)));
    }

    private static bool Near(Vector3d first, Vector3d second) => Length(first.Subtract(second)) <= PartsTolerance;
    private static bool IsModelPoint(Point3d point) => point.IsFinite && point.MaximumMagnitude <= 1e9;
}
