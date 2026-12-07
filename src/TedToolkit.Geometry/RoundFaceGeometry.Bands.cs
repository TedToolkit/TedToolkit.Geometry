// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular band classifier in SolidCore's teeth/round_face.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A circular or cylindrical support specified by its center or axis origin, axes and radius.</summary>
public readonly record struct RoundFaceSupport(Point3d Origin, Vector3d XAxis, Vector3d YAxis, double Radius);

/// <summary>An edge used to test whether the cylindrical band is interrupted.</summary>
public readonly record struct RoundFaceBandEdge(RoundFaceSupport? Circle, bool IsLine, (Point3d Start, Point3d End)? Ends,
    ImmutableArray<Point3d> Samples = default);

/// <summary>A face supported by a cylinder, with the edges of its boundary.</summary>
public sealed record RoundFaceBand(RoundFaceSupport Cylinder, ImmutableArray<RoundFaceBandEdge> Edges);

public static partial class RoundFaceGeometry
{
    /// <summary>Tests whether every matching cylindrical face is bounded by rims and axial seams.</summary>
    /// <remarks>Other curves are classified using the supplied interior samples and endpoints.</remarks>
    /// <exception cref="RoundFaceQueryException">The seat or radius is invalid, or the body has no matching band.</exception>
    public static bool IsWholeBand(RoundFaceSeat seat, double radius, ReadOnlySpan<RoundFaceBand> faces)
    {
        if (!IsRadius(radius))
            throw new RoundFaceQueryException(RoundFaceRefusal.Number);
        if (!seat.Origin.IsFinite || !seat.XAxis.Cross(seat.YAxis).TryUnitize(out var axis))
            throw new RoundFaceQueryException(RoundFaceRefusal.Seat);
        var near = Clearance(radius);
        var found = false;
        foreach (var face in faces)
        {
            if (!IsOnCylinder(face.Cylinder, seat.Origin, axis, radius, near, 1e-9))
                continue;
            found = true;
            if (face.Edges.IsDefaultOrEmpty)
                continue;
            foreach (var edge in face.Edges)
                if (!BoundsWholeBand(edge, seat.Origin, axis, radius, near))
                    return false;
        }
        return found ? true : throw new RoundFaceQueryException(RoundFaceRefusal.NoBand);
    }

    private static bool BoundsWholeBand(RoundFaceBandEdge edge, Point3d origin, Vector3d axis, double radius, double near)
    {
        if (edge.Circle is { } circle)
            return IsOnCylinder(circle, origin, axis, radius, near, 1e-6);
        if (edge.Ends is not { } endpoints)
            return false;
        var (start, end) = endpoints;
        var chord = end.OffsetFrom(start);
        var length = chord.Length;
        var seam = length > near && chord.Cross(axis).Length <= 1e-6 * length;
        if (edge.IsLine)
            return seam;
        if (edge.Samples.IsDefaultOrEmpty)
            return false;

        var straight = seam;
        var direction = seam ? chord.Divide(length) : default;
        var level = start.OffsetFrom(origin).Dot(axis);
        var rim = OnRim(start) && OnRim(end);
        foreach (var point in edge.Samples)
        {
            straight &= DistanceToAxis(point, start, direction) <= near;
            rim &= OnRim(point);
            if (!straight && !rim)
                return false;
        }
        return straight || rim;

        bool OnRim(Point3d point) => Math.Abs(DistanceToAxis(point, origin, axis) - radius) <= near &&
            Math.Abs(point.OffsetFrom(origin).Dot(axis) - level) <= near;
    }

    private static bool IsOnCylinder(RoundFaceSupport round, Point3d origin, Vector3d axis, double radius, double near, double lean) =>
        round.XAxis.Cross(round.YAxis).TryUnitize(out var ownAxis) &&
        Math.Abs(round.Radius - radius) <= near && ownAxis.Cross(axis).Length <= lean &&
        DistanceToAxis(round.Origin, origin, axis) <= near;

    private static double DistanceToAxis(Point3d point, Point3d origin, Vector3d axis)
    {
        var offset = point.OffsetFrom(origin);
        return offset.Subtract(axis.Scale(offset.Dot(axis))).Length;
    }
}
