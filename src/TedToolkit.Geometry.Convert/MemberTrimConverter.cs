// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight stock records in SolidCore's solidcore-convert/src/frame.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts exact straight member layouts and trim planes.</summary>
public static class MemberTrimConverter
{
    /// <summary>Writes the section frame, direction, length and local bounds without reconstructing them.</summary>
    public static StraightMemberRecord ToRecord(StraightMember3d member) =>
        new(Write(member.Section), Write(member.Direction), member.Length, WritePoint(member.SectionBounds.Min), WritePoint(member.SectionBounds.Max));

    /// <summary>Validates the portable section and keeps its original fields unchanged.</summary>
    public static bool TryToKernel(StraightMemberRecord source, out StraightMember3d member)
    {
        member = default;
        return TryReadSection(source.Section, out var section) &&
            StraightMember3d.TryFromParts(section, ReadVector(source.Direction), source.Length, ReadBounds(source.Min, source.Max), out member);
    }

    internal static bool TryReadSection(FrameRecord source, out Frame3d section) =>
        Frame3d.TryReadOrthonormalAxes(Read(source.Origin), ReadVector(source.XAxis), ReadVector(source.YAxis), out section);

    internal static Bounds2d ReadBounds(Coordinate2 min, Coordinate2 max) => new(min.X, min.Y, max.X, max.Y);
    internal static Point2d ReadPoint(Coordinate2 point) => new(point.X, point.Y);

    internal static MemberEndPlanes ReadEnds(MemberEndPlanesRecord source) =>
        new(source.Start is { } start ? ReadPlane(start) : null, source.End is { } end ? ReadPlane(end) : null);

    internal static Plane3d ReadPlane(FrameRecord frame) =>
        new(Read(frame.Origin), ReadVector(frame.XAxis).Cross(ReadVector(frame.YAxis)));

    internal static MemberCutPlaneRecord WritePlane(Plane3d plane) => new(Write(plane.Origin), Write(plane.Normal));
    private static Coordinate2 WritePoint(Point2d point) => new(point.X, point.Y);
}
