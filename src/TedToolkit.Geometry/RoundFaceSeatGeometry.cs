// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/seat.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An oriented cylindrical wall between two axial stations.</summary>
/// <param name="Axis">The axis line with a unit direction.</param>
/// <param name="Radius">The radius in model units.</param>
/// <param name="Start">The first signed station from the axis origin.</param>
/// <param name="End">The last signed station from the axis origin.</param>
public readonly record struct CylindricalFace(Line3d Axis, double Radius, double Start, double End);

/// <summary>The outcome of locating a cylindrical seat.</summary>
public enum RoundFaceSeatRefusal
{
    /// <summary>A seat was located.</summary>
    None,
    /// <summary>The angle reference has no finite direction.</summary>
    NoDirection,
    /// <summary>The selected end and axis do not define a plane.</summary>
    NoPlane,
    /// <summary>The wall length or radius is nonpositive or nonfinite.</summary>
    NoSize,
}

/// <summary>The cross product length of two line directions and the distance from the line origin to the axis.</summary>
public readonly record struct RoundFaceAxisGap(double Lean, double Distance);

/// <summary>The full chord length and the chord's cross product length with the axis direction.</summary>
public readonly record struct RoundFaceChordGap(double Length, double Lean);

/// <summary>Locates a seat on a cylindrical wall and measures geometry relative to its end plane.</summary>
/// <remarks>Plane placements use the origin and the X and Y axes. Their cross product defines the normal.</remarks>
public static class RoundFaceSeatGeometry
{
    private const double MinimumDirectionLength = 1e-9;
    private const double MinimumDistinguishingTurnSine = 1e-3;
    private static readonly Vector3d WorldX = new(1, 0, 0);
    private static readonly Vector3d WorldY = new(0, 1, 0);
    private static readonly Vector3d WorldZ = new(0, 0, 1);

    /// <summary>Gets the angle-zero direction and canonical orientation of the axis.</summary>
    /// <param name="axis">The cylinder's unit axis direction.</param>
    /// <param name="zero">The projected angle-zero direction on success.</param>
    /// <param name="orientedAxis">The supplied axis pointing toward the selected positive world axis on success.</param>
    /// <returns>True when the projected reference direction is usable. Ties select Z, then X, then Y.</returns>
    public static bool TryGetAngleZero(Vector3d axis, out Vector3d zero, out Vector3d orientedAxis)
    {
        zero = default;
        orientedAxis = default;
        var x = Math.Abs(axis.X);
        var y = Math.Abs(axis.Y);
        var z = Math.Abs(axis.Z);
        var (world, reference) = z >= x && z >= y ? (WorldZ, WorldX) : x >= y ? (WorldX, WorldY) : (WorldY, WorldZ);
        var oriented = axis.Dot(world) < 0 ? axis.Scale(-1) : axis;
        var projection = Across(reference, oriented);
        var length = Length(projection);
        if (!(length > MinimumDirectionLength && double.IsFinite(length)))
            return false;
        zero = projection.Divide(length);
        orientedAxis = oriented;
        return true;
    }

    /// <summary>Measures the unsigned radial distance to the infinite cylinder supporting the wall.</summary>
    public static double DistanceToCylinder(CylindricalFace face, Point3d point) =>
        Math.Abs(Length(Across(point.OffsetFrom(face.Axis.Origin), face.Axis.Direction)) - face.Radius);

    /// <summary>Checks whether the point is axially closer to the start station, with ties assigned to the start.</summary>
    public static bool IsNearerStart(CylindricalFace face, Point3d point)
    {
        var station = point.GetSignedProjection(face.Axis.Origin, face.Axis.Direction);
        return Math.Abs(station - face.Start) <= Math.Abs(face.End - station);
    }

    /// <summary>Locates the seat on the end nearest the supplied start point or the pick.</summary>
    /// <param name="face">A cylindrical wall with its oriented axis, radius, and end stations.</param>
    /// <param name="pick">The point to project radially onto the cylinder. An on-axis point keeps its coordinates.</param>
    /// <param name="start">An optional reference for choosing the free end instead of using the pick.</param>
    /// <param name="seat">The orthonormal seat on success, otherwise the default value.</param>
    /// <param name="refusal">The reason the seat could not be located, or <see cref="RoundFaceSeatRefusal.None"/>.</param>
    /// <returns>True when the selected end gives a plane and the wall has positive finite size.</returns>
    public static bool TryCreateSeat(CylindricalFace face, Point3d pick, Point3d? start, out RoundFaceSeat seat,
        out RoundFaceSeatRefusal refusal)
    {
        seat = default;
        var axis = face.Axis.Direction;
        var atStart = IsNearerStart(face, start ?? pick);
        var origin = face.Axis.Evaluate(atStart ? face.Start : face.End);
        if (!TryGetAngleZero(axis, out var x, out var oriented))
        {
            refusal = RoundFaceSeatRefusal.NoDirection;
            return false;
        }
        var y = oriented.Cross(x);
        if (!(Length(x.Cross(y)) > MinimumDirectionLength) || !Frame3d.TryCreateOrthonormal(origin, x, y, out var frame))
        {
            refusal = RoundFaceSeatRefusal.NoPlane;
            return false;
        }
        var room = face.End - face.Start;
        if (!(double.IsFinite(room) && room > 0 && double.IsFinite(face.Radius) && face.Radius > 0))
        {
            refusal = RoundFaceSeatRefusal.NoSize;
            return false;
        }
        var into = atStart ? axis : axis.Scale(-1);
        var inward = into.Dot(frame.XAxis.Cross(frame.YAxis)) > 0 ? 1 : -1;
        var across = Across(pick.OffsetFrom(face.Axis.Origin), axis);
        var length = Length(across);
        var referencePoint = length > 0 ? pick.Along(across, face.Radius / length - 1) : pick;
        seat = new(frame.Origin, frame.XAxis, frame.YAxis, inward, room, referencePoint);
        refusal = RoundFaceSeatRefusal.None;
        return true;
    }

    /// <summary>Gets the three radial starting candidates and the axis point in the end plane nearest the pick.</summary>
    /// <remarks>The radial candidates run toward the rim for a shaft and toward the rim from outside for a bore.
    /// An undefined angle reference yields an empty array.</remarks>
    public static ImmutableArray<Point3d> GetStartCandidates(CylindricalFace face, Point3d pick, bool bore)
    {
        if (!TryGetAngleZero(face.Axis.Direction, out var x, out _))
            return [];
        var end = face.Axis.Evaluate(IsNearerStart(face, pick) ? face.Start : face.End);
        var sign = bore ? 1 : -1;
        return [end.Along(x, face.Radius * (1 + sign * 0.5)), end.Along(x, face.Radius * (1 + sign * 0.25)),
            end.Along(x, face.Radius * (1 + sign * 0.1)), end];
    }

    /// <summary>Gets the cross product of the plane's authored X and Y axes.</summary>
    public static Vector3d GetNormal(Transform3d plane) => plane.XAxis.Cross(plane.YAxis);

    /// <summary>Moves a point radially by a signed distance, leaving points on the axis where they are.</summary>
    /// <remarks>The plane uses a unit normal and its origin lies on the axis.</remarks>
    public static Point3d MoveRadially(Transform3d plane, Point3d point, double distance)
    {
        var across = Across(point.OffsetFrom(plane.Origin), GetNormal(plane));
        var length = Length(across);
        return length > 0 ? point.Along(across, distance / length) : point;
    }

    /// <summary>Tries to map world positions into the frame defined by the plane's origin and axes.</summary>
    /// <returns>True when the placement is proved regular and its inverse has finite coefficients.</returns>
    public static bool TryGetWorldToFrame(Transform3d plane, out Transform3d inverse) =>
        new Transform3d(plane.Origin, plane.XAxis, plane.YAxis).TryInvertRegularAffine(out inverse, minimumRatio: 0);

    /// <summary>Measures the placement of a line relative to a reference axis.</summary>
    /// <remarks>The two directions are unit vectors when the lean is interpreted as the sine of their angle.</remarks>
    public static RoundFaceAxisGap GetAxisGap(Line3d axis, Line3d line) =>
        new(Length(line.Direction.Cross(axis.Direction)), axis.ClosestPointTo(line.Origin).Distance);

    /// <summary>Measures the length of a chord and its cross product length with an axis direction.</summary>
    public static RoundFaceChordGap GetChordGap(Vector3d axis, Point3d start, Point3d end)
    {
        var chord = end.OffsetFrom(start);
        return new(Length(chord), Length(chord.Cross(axis)));
    }

    /// <summary>Gets the angle in radians from the plane's X axis to the midpoint of the box.</summary>
    public static double GetCenterAngle(Transform3d plane, Bounds3d bounds)
    {
        var center = bounds.Midpoint.OffsetFrom(plane.Origin);
        return Math.Atan2(center.Dot(plane.YAxis), center.Dot(plane.XAxis));
    }

    /// <summary>Gets the signed turn in radians from the original angle to the copy's angle.</summary>
    public static double GetCopyTurn(double from, double to, bool reverse) => reverse ? -(to - from) : to - from;

    /// <summary>Checks whether the magnitude of the turn's sine exceeds 0.001 and distinguishes the senses of rotation.</summary>
    public static bool DistinguishesTurnSense(double from, double to) => Math.Abs(Math.Sin(to - from)) > MinimumDistinguishingTurnSine;

    /// <summary>Checks whether the box center is angularly closer to the reflected turn than to the requested turn.</summary>
    public static bool IsTurnedBack(Transform3d plane, Bounds3d bounds, double from, double to)
    {
        var center = GetCenterAngle(plane, bounds);
        var mirror = from - (to - from);
        return Math.Cos(center - mirror) > Math.Cos(center - to);
    }

    /// <summary>Gets the signed quarter turn in radians from the end plane into the wall.</summary>
    public static double GetInwardQuarterTurn(double inward, bool reverse) => (Math.PI / 2) * inward * (reverse ? -1 : 1);

    /// <summary>Checks whether the box reaches inward at least as far as it reaches outward from the plane.</summary>
    /// <remarks>An indeterminate projection is treated as inward.</remarks>
    public static bool IsInward(Transform3d plane, double inward, Bounds3d bounds)
    {
        var (low, high) = bounds.GetProjectionEnds(plane.Origin, GetNormal(plane).Scale(inward));
        return !(high < -low);
    }

    private static Vector3d Across(Vector3d offset, Vector3d axis) => offset.Subtract(axis.Scale(offset.Dot(axis)));

    // Seat measurements use the native squared length, including its overflow and underflow behavior.
    private static double Length(Vector3d vector) => Math.Sqrt(vector.LengthSquared);
}
