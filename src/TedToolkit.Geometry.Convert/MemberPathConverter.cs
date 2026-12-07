// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the stock path in SolidCore's solidcore-convert/src/frame.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts exact member path pieces between geometry and portable records.</summary>
public static class MemberPathConverter
{
    /// <summary>Writes a validated piece without recomputing its endpoints or tangents.</summary>
    /// <exception cref="ArgumentException">The piece has no exact segment.</exception>
    public static MemberPathPieceRecord ToRecord(MemberPathPiece3d piece)
    {
        MemberPathSegmentRecord segment;
        if (piece.Segment.Line is { } line)
            segment = new MemberPathSegmentRecord.Line(Write(line.Start), Write(line.End));
        else if (piece.Segment.Rotation is { } arc)
            segment = new MemberPathSegmentRecord.Arc(Write(arc.Start), Write(arc.Center), Write(arc.Axis), arc.AngleRadians);
        else
            throw new ArgumentException("The path piece requires an exact line or arc.", nameof(piece));
        return new(Write(piece.Start), Write(piece.End), Write(piece.StartTangent), Write(piece.EndTangent), segment);
    }

    /// <summary>Validates a portable path piece and retains its stored fields unchanged.</summary>
    public static bool TryToKernel(MemberPathPieceRecord record, out MemberPathPiece3d piece)
    {
        SweepPathSegment segment = record.Segment switch
        {
            MemberPathSegmentRecord.Line line => new(new LineSegment3d(Read(line.Start), Read(line.End))),
            MemberPathSegmentRecord.Arc arc => new(new SweepPathRotation(Read(arc.Start), Read(arc.Center), ReadVector(arc.Axis), arc.AngleRadians)),
            _ => default,
        };
        return MemberPathPiece3d.TryFromParts(Read(record.Start), Read(record.End), ReadVector(record.StartTangent),
            ReadVector(record.EndTangent), segment, out piece);
    }
}
