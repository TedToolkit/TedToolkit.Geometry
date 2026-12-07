// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/frame_member.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Prepares portable exact paths, end frames, and clearance for frame stock.</summary>
public static class MemberPathOperations
{
    /// <summary>Creates a finite straight member from its endpoints.</summary>
    public static bool TryCreateLine(Coordinate3 start, Coordinate3 end, out MemberPathPieceRecord piece)
    {
        var success = MemberPathPiece3d.TryCreateLine(Read(start), Read(end), out var line);
        piece = success ? MemberPathConverter.ToRecord(line) : default;
        return success;
    }

    /// <summary>Creates a line from the supplied interval on its original parameterization.</summary>
    public static bool TryCreateRetainedLine(SegmentRecord source, TrimIntervalRecord interval, out MemberPathPieceRecord piece)
    {
        ArgumentNullException.ThrowIfNull(source);
        var success = MemberPathPiece3d.TryCreateRetainedLine(new(Read(source.Start), Read(source.End)), interval.Start, interval.End,
            out var line);
        piece = success ? MemberPathConverter.ToRecord(line) : default;
        return success;
    }

    /// <summary>Creates an open positive arc from its exact circle and ends.</summary>
    public static bool TryCreateSpatialArc(Coordinate3 start, Coordinate3 end, Coordinate3 center, Coordinate3 normal, double radius,
        out MemberPathPieceRecord piece)
    {
        var success = MemberPathPiece3d.TryCreateSpatialArc(Read(start), Read(end), Read(center), ReadVector(normal), radius,
            out var arc);
        piece = success ? MemberPathConverter.ToRecord(arc) : default;
        return success;
    }

    /// <summary>Places a planar line or signed circular arc into the supplied orthonormal frame.</summary>
    public static bool TryCreatePlanar(FrameRecord plane, ProfileSegmentRecord source, out MemberPathPieceRecord piece)
    {
        ArgumentNullException.ThrowIfNull(source);
        piece = default;
        if (source is not (ProfileLineRecord or ProfileArcRecord) ||
            !Frame3d.TryReadOrthonormalAxes(Read(plane.Origin), ReadVector(plane.XAxis), ReadVector(plane.YAxis), out var frame) ||
            !MemberPathPiece3d.TryCreatePlanar(frame, PlanarProfileConverter.ToKernel(source), out var result))
            return false;
        piece = MemberPathConverter.ToRecord(result);
        return true;
    }

    /// <summary>Read the length of a valid straight member. A valid arc returns a null length.</summary>
    public static bool TryGetLineLength(MemberPathPieceRecord piece, out double? length)
    {
        var success = MemberPathConverter.TryToKernel(piece, out var source);
        length = source.LineLength;
        return success;
    }

    /// <summary>Reverses individual pieces as needed and preserves their supplied traversal order.</summary>
    public static MemberPathResult Orient(ReadOnlySpan<MemberPathPieceRecord> pieces, out ImmutableArray<MemberPathPieceRecord> oriented)
    {
        oriented = [];
        var read = ReadPieces(pieces, out var path);
        if (!read.Succeeded)
            return read;
        var result = MemberPathGeometry3d.Orient(path, out var output);
        if (result.Succeeded)
            oriented = [.. output.Select(MemberPathConverter.ToRecord)];
        return result;
    }

    /// <summary>Gets the portable section axes measured from the preferred world-up orientation.</summary>
    public static bool TryGetAxes(Coordinate3 direction, double turnRadians, out (Coordinate3 X, Coordinate3 Y) axes)
    {
        var success = MemberPathGeometry3d.TryGetAxes(ReadVector(direction), turnRadians, out var result);
        axes = (Write(result.X), Write(result.Y));
        return success;
    }

    /// <summary>Gets the starting frame positioned at the given profile anchor.</summary>
    public static MemberPathResult GetSectionPlane(MemberPathPieceRecord first, Coordinate2 anchor, double turnRadians, out FrameRecord frame)
    {
        frame = default;
        if (!MemberPathConverter.TryToKernel(first, out var piece))
            return InvalidPiece(first, 0);
        if (!MemberPathGeometry3d.TryGetSectionPlane(piece, new(anchor.X, anchor.Y), turnRadians, out var result))
            return new(MemberPathError.Frame);
        frame = Write(result);
        return default;
    }

    /// <summary>Gets the offset section frames at both ends, carrying their axes through all bends.</summary>
    public static MemberPathResult GetTerminalPlanes(ReadOnlySpan<MemberPathPieceRecord> pieces, Coordinate2 anchor, double turnRadians,
        out (FrameRecord Start, FrameRecord End) frames)
    {
        frames = default;
        var read = ReadPieces(pieces, out var path);
        if (!read.Succeeded)
            return read;
        var result = MemberPathGeometry3d.GetTerminalPlanes(path, new(anchor.X, anchor.Y), turnRadians, out var planes);
        if (result.Succeeded)
            frames = (Write(planes.Start), Write(planes.End));
        return result;
    }

    /// <summary>Checks the exact profile enclosure against each transported bend axis.</summary>
    public static MemberPathResult CheckBendClearance(ReadOnlySpan<MemberPathPieceRecord> pieces, PlanarProfileRegionRecord region,
        Coordinate2 anchor, double turnRadians)
    {
        ArgumentNullException.ThrowIfNull(region);
        var read = ReadPieces(pieces, out var path);
        if (!read.Succeeded)
            return read;
        try
        {
            return MemberPathGeometry3d.CheckBendClearance(path, PlanarProfileConverter.ToKernel(region),
                new(anchor.X, anchor.Y), turnRadians);
        }
        catch (ArgumentException)
        {
            return new(MemberPathError.Profile);
        }
    }

    private static MemberPathResult ReadPieces(ReadOnlySpan<MemberPathPieceRecord> source, out MemberPathPiece3d[] path)
    {
        path = [];
        if (source.Length is < 1 or > MemberPathGeometry3d.MaximumPieces)
            return new(MemberPathError.Count);
        var pieces = new MemberPathPiece3d[source.Length];
        for (var i = 0; i < pieces.Length; i++)
            if (!MemberPathConverter.TryToKernel(source[i], out pieces[i]))
                return InvalidPiece(source[i], i);
        path = pieces;
        return default;
    }

    private static MemberPathResult InvalidPiece(MemberPathPieceRecord piece, int index) =>
        new(piece.Segment is MemberPathSegmentRecord.Arc ? MemberPathError.Arc : MemberPathError.Line, index);
}
