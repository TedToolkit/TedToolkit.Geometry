// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight member layout in SolidCore's prism/member.rs.

namespace TedToolkit.Geometry;

/// <summary>A straight member with its section frame, box, and original length.</summary>
public readonly record struct StraightMember3d
{
    private const double FrameTolerance = 1e-9;

    private StraightMember3d(Frame3d section, Vector3d direction, double length, Bounds2d sectionBounds)
    {
        Section = section;
        Direction = direction;
        Length = length;
        SectionBounds = sectionBounds;
    }

    /// <summary>Gets the profile's coordinate frame at the start of the member.</summary>
    public Frame3d Section { get; }
    /// <summary>Gets the direction of the line from start to end.</summary>
    public Vector3d Direction { get; }
    /// <summary>Gets the original line length.</summary>
    public double Length { get; }
    /// <summary>Gets the section's bounding box in the profile frame.</summary>
    public Bounds2d SectionBounds { get; }

    /// <summary>Lays out a section along a straight line.</summary>
    public static bool TryCreate(Frame3d section, LineSegment3d line, Bounds2d sectionBounds, out StraightMember3d member)
    {
        member = default;
        var offset = line.End.OffsetFrom(line.Start);
        return offset.TryUnitize(out var direction) &&
            TryFromParts(section, direction, Math.Sqrt(offset.LengthSquared), sectionBounds, out member);
    }

    /// <summary>Validates and keeps the supplied frame, unit direction, length, and section bounds as given.</summary>
    public static bool TryFromParts(Frame3d section, Vector3d direction, double length, Bounds2d sectionBounds, out StraightMember3d member)
    {
        member = default;
        var x = section.XAxis;
        var y = section.YAxis;
        if (!section.Origin.IsFinite || !(length > 0 && double.IsFinite(length)) ||
            !sectionBounds.IsValid || !sectionBounds.Min.IsFinite || !sectionBounds.Max.IsFinite ||
            !Unit(x) || !Unit(y) || !Unit(direction) || !(Math.Abs(x.Dot(y)) <= FrameTolerance))
            return false;
        member = new(section, direction, length, sectionBounds);
        return true;
    }

    internal Point3d At(Point2d point, double level = 0) => Section.Origin.Along(Section.XAxis, point.X)
        .Along(Section.YAxis, point.Y).Along(Section.ZAxis, level);

    private static bool Unit(Vector3d value) => Math.Abs(Math.Sqrt(value.LengthSquared) - 1) <= FrameTolerance;
}
