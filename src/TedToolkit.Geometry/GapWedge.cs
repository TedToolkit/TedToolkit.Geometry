// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/gap_wedge.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The planar chamfer or cylindrical round that defines a wedge at a gap.</summary>
public abstract record GapFaceDefinition
{
    private GapFaceDefinition() { }

    /// <summary>A planar chamfer with its outward unit normal.</summary>
    public sealed record Plane(Vector3d Normal) : GapFaceDefinition;

    /// <summary>A round with its cylindrical support and whether its material normal points away from the axis.</summary>
    public sealed record Cylinder(AnalyticSurfaceDefinition.Cylinder Support, bool IsConvex) : GapFaceDefinition;
}

/// <summary>A wall or end plane, expressed by normal dot position equal to its offset.</summary>
/// <param name="Face">The caller's face identifier.</param>
/// <param name="Normal">The plane normal.</param>
/// <param name="Offset">The plane's offset in the given normal equation.</param>
public readonly record struct GapWallPlane(BrepFaceId Face, Vector3d Normal, double Offset);

/// <summary>A half-space of a gap wedge, expressed by normal dot position at or below its offset.</summary>
/// <param name="Normal">The outward normal of the half-space.</param>
/// <param name="Offset">The boundary plane's offset.</param>
/// <param name="Face">The corresponding source face, or null for the plane through the straight gap edges.</param>
public readonly record struct GapWedgeSide(Vector3d Normal, double Offset, BrepFaceId? Face);

/// <summary>The wedge between the gap face and the corner formed by its neighboring walls.</summary>
/// <param name="Sides">The half-spaces intersected to obtain the wedge.</param>
/// <param name="ShouldAdd">Whether closing the gap adds the wedge to the body.</param>
/// <param name="FaceMiddle">The central point of the deleted face.</param>
/// <param name="OppositeSegmentPoint">For a round, the point halfway from the chord plane to the round's middle.</param>
public sealed record GapWedge(ImmutableArray<GapWedgeSide> Sides, bool ShouldAdd, Point3d FaceMiddle, Point3d? OppositeSegmentPoint);

/// <summary>Constructs half-spaces for closing the gap left by a round or chamfer.</summary>
public static class GapWedgeQueries
{
    /// <summary>Finds a wedge from parallel gap edges and their two uniquely identified walls.</summary>
    /// <param name="first">The first straight edge bordering the gap.</param>
    /// <param name="second">The second straight edge bordering the gap.</param>
    /// <param name="face">The deleted face's cylindrical or planar support.</param>
    /// <param name="planes">The wall and end planes, in the desired order of the result.</param>
    /// <param name="tolerance">The positive distance allowed when identifying which plane holds each edge.</param>
    /// <param name="wedge">The oriented sides and witnesses on success.</param>
    /// <returns>True when the specified planes bound a wedge.</returns>
    public static bool TryCreate(LineSegment3d first, LineSegment3d second, GapFaceDefinition face,
        ReadOnlySpan<GapWallPlane> planes, double tolerance, [NotNullWhen(true)] out GapWedge? wedge)
    {
        ArgumentNullException.ThrowIfNull(face);
        wedge = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !first.Start.IsFinite || !first.End.IsFinite ||
            !second.Start.IsFinite || !second.End.IsFinite || !EntryRiseQueries.TryGetUnitDirection(first.End.OffsetFrom(first.Start), out var along))
            return false;
        var across = second.Start.OffsetFrom(first.Start);
        if (second.End.OffsetFrom(second.Start).Cross(along).Length > tolerance || across.Cross(along).Length <= tolerance)
            return false;

        if (FindWall(first, planes, tolerance) is not { } a || FindWall(second, planes, tolerance) is not { } b || a.Face == b.Face)
            return false;
        var average = first.Start.Midpoint(first.End).Midpoint(second.Start.Midpoint(second.End));
        if (!TryReadMiddle(face, average, along, out var middle, out var normal, out var segment))
            return false;

        var cross = b.Normal.Cross(along);
        var determinant = a.Normal.Dot(cross);
        if (Math.Abs(determinant) < 1e-9)
            return false;
        var corner = cross.Scale(a.Offset).Add(along.Cross(a.Normal).Scale(b.Offset))
            .Add(a.Normal.Cross(b.Normal).Scale(middle.GetSignedProjection(default, along))).Divide(determinant).AsPoint();
        var toward = corner.GetSignedProjection(middle, normal);
        if (!corner.IsFinite || !double.IsFinite(toward) || Math.Abs(toward) <= tolerance ||
            !EntryRiseQueries.TryGetUnitDirection(along.Cross(across), out var chordNormal))
            return false;

        var sides = ImmutableArray.CreateBuilder<GapWedgeSide>(planes.Length + 1);
        foreach (var plane in planes)
        {
            if (!Orient(plane.Normal, plane.Offset, plane.Face, middle))
                return false;
        }
        if (!Orient(chordNormal, first.Start.GetSignedProjection(default, chordNormal), null, corner))
            return false;
        wedge = new(sides.MoveToImmutable(), toward > 0, middle, segment);
        return true;

        bool Orient(Vector3d n, double offset, BrepFaceId? source, Point3d interior)
        {
            var sign = interior.GetSignedProjection(default, n) - offset;
            if (!double.IsFinite(sign) || Math.Abs(sign) <= tolerance)
                return false;
            sides.Add(sign < 0 ? new(n, offset, source) : new(n.Scale(-1), -offset, source));
            return true;
        }
    }

    private static GapWallPlane? FindWall(LineSegment3d line, ReadOnlySpan<GapWallPlane> planes, double tolerance)
    {
        GapWallPlane? found = null;
        foreach (var plane in planes)
        {
            if (!(Math.Abs(line.Start.GetSignedProjection(default, plane.Normal) - plane.Offset) <= tolerance &&
                Math.Abs(line.End.GetSignedProjection(default, plane.Normal) - plane.Offset) <= tolerance))
                continue;
            if (found.HasValue)
                return null;
            found = plane;
        }
        return found;
    }

    private static bool TryReadMiddle(GapFaceDefinition face, Point3d average, Vector3d edge,
        out Point3d middle, out Vector3d normal, out Point3d? segment)
    {
        (middle, normal, segment) = (average, default, null);
        if (face is GapFaceDefinition.Plane plane)
        {
            normal = plane.Normal;
            return normal.IsFinite;
        }
        if (face is not GapFaceDefinition.Cylinder { Support: { } cylinder } round ||
            !cylinder.Axis.IsFinite || cylinder.Axis.Cross(edge).Length > 1e-9 || !double.IsFinite(cylinder.Radius))
            return false;
        var nearAxis = cylinder.Origin.Along(cylinder.Axis, average.GetSignedProjection(cylinder.Origin, cylinder.Axis));
        if (!EntryRiseQueries.TryGetUnitDirection(average.OffsetFrom(nearAxis), out var radial))
            return false;
        middle = nearAxis.Along(radial, cylinder.Radius);
        normal = round.IsConvex ? radial : radial.Scale(-1);
        segment = middle.Midpoint(average);
        return middle.IsFinite;
    }
}
