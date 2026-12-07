// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts seat operations in solidcore-ops/src/shaft_spline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Locates and measures seats on portable cylindrical faces.</summary>
public static class RoundFaceSeatOperations
{
    /// <inheritdoc cref="RoundFaceSeatGeometry.DistanceToCylinder" path="/summary"/>
    public static double DistanceToCylinder(CylindricalFaceRecord face, Coordinate3 point) =>
        RoundFaceSeatGeometry.DistanceToCylinder(RoundFaceConverter.ToKernel(face), Read(point));

    /// <inheritdoc cref="RoundFaceSeatGeometry.IsNearerStart" path="/summary"/>
    public static bool IsNearerStart(CylindricalFaceRecord face, Coordinate3 point) =>
        RoundFaceSeatGeometry.IsNearerStart(RoundFaceConverter.ToKernel(face), Read(point));

    /// <inheritdoc cref="RoundFaceSeatGeometry.TryCreateSeat"/>
    public static bool TryCreateSeat(CylindricalFaceRecord face, Coordinate3 pick, Coordinate3? start,
        out RoundFaceSeatRecord seat, out RoundFaceSeatRefusal refusal)
    {
        var success = RoundFaceSeatGeometry.TryCreateSeat(RoundFaceConverter.ToKernel(face), Read(pick),
            start is { } value ? Read(value) : null, out var located, out refusal);
        seat = success ? RoundFaceConverter.ToRecord(located) : default;
        return success;
    }

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetStartCandidates" path="/summary|/remarks"/>
    public static ImmutableArray<Coordinate3> GetStartCandidates(CylindricalFaceRecord face, Coordinate3 pick, bool bore) =>
        Write(RoundFaceSeatGeometry.GetStartCandidates(RoundFaceConverter.ToKernel(face), Read(pick), bore).AsSpan());

    /// <inheritdoc cref="RoundFaceSeatGeometry.MoveRadially" path="/summary|/remarks"/>
    public static Coordinate3 MoveRadially(FrameRecord plane, Coordinate3 point, double distance) =>
        Write(RoundFaceSeatGeometry.MoveRadially(ReadPlacement(plane), Read(point), distance));

    /// <inheritdoc cref="RoundFaceSeatGeometry.TryGetWorldToFrame" path="/summary|/returns"/>
    public static bool TryGetWorldToFrame(FrameRecord plane, out Transform3d inverse) =>
        RoundFaceSeatGeometry.TryGetWorldToFrame(ReadPlacement(plane), out inverse);

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetAxisGap" path="/summary|/remarks"/>
    public static RoundFaceAxisGapRecord GetAxisGap(Coordinate3 axisPoint, Coordinate3 axis, Coordinate3 point,
        Coordinate3 direction) => RoundFaceConverter.ToRecord(RoundFaceSeatGeometry.GetAxisGap(
        new(Read(axisPoint), ReadVector(axis)), new(Read(point), ReadVector(direction))));

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetChordGap" path="/summary"/>
    public static RoundFaceChordGapRecord GetChordGap(Coordinate3 axis, Coordinate3 start, Coordinate3 end) =>
        RoundFaceConverter.ToRecord(RoundFaceSeatGeometry.GetChordGap(ReadVector(axis), Read(start), Read(end)));

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetCenterAngle" path="/summary"/>
    public static double GetCenterAngle(FrameRecord plane, Coordinate3 minimum, Coordinate3 maximum) =>
        RoundFaceSeatGeometry.GetCenterAngle(ReadPlacement(plane), ReadBounds(minimum, maximum));

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetCopyTurn"/>
    public static double GetCopyTurn(double from, double to, bool reverse) => RoundFaceSeatGeometry.GetCopyTurn(from, to, reverse);

    /// <inheritdoc cref="RoundFaceSeatGeometry.DistinguishesTurnSense"/>
    public static bool DistinguishesTurnSense(double from, double to) => RoundFaceSeatGeometry.DistinguishesTurnSense(from, to);

    /// <inheritdoc cref="RoundFaceSeatGeometry.IsTurnedBack" path="/summary"/>
    public static bool IsTurnedBack(FrameRecord plane, Coordinate3 minimum, Coordinate3 maximum, double from, double to) =>
        RoundFaceSeatGeometry.IsTurnedBack(ReadPlacement(plane), ReadBounds(minimum, maximum), from, to);

    /// <inheritdoc cref="RoundFaceSeatGeometry.GetInwardQuarterTurn"/>
    public static double GetInwardQuarterTurn(double inward, bool reverse) => RoundFaceSeatGeometry.GetInwardQuarterTurn(inward, reverse);

    /// <inheritdoc cref="RoundFaceSeatGeometry.IsInward" path="/summary|/remarks"/>
    public static bool IsInward(FrameRecord plane, double inward, Coordinate3 minimum, Coordinate3 maximum) =>
        RoundFaceSeatGeometry.IsInward(ReadPlacement(plane), inward, ReadBounds(minimum, maximum));

    /// <inheritdoc cref="Point2d.DistanceTo" path="/summary"/>
    public static double DistanceBetween(Coordinate2 start, Coordinate2 end) =>
        new Point2d(start.X, start.Y).DistanceTo(new(end.X, end.Y));

    private static Transform3d ReadPlacement(FrameRecord plane) => new(Read(plane.Origin), ReadVector(plane.XAxis), ReadVector(plane.YAxis));
    private static Bounds3d ReadBounds(Coordinate3 lo, Coordinate3 hi) => new(lo.X, lo.Y, lo.Z, hi.X, hi.Y, hi.Z);
}
