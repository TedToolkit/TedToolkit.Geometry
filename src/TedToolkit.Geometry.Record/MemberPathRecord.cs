using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The exact straight or circular sweep geometry of one member path piece.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(MemberPathSegmentRecord.Line), "line")]
[JsonDerivedType(typeof(MemberPathSegmentRecord.Arc), "arc")]
public abstract record MemberPathSegmentRecord
{
    /// <summary>The original starting and ending coordinates of a straight segment.</summary>
    public sealed record Line(Coordinate3 Start, Coordinate3 End) : MemberPathSegmentRecord;

    /// <summary>The original start, center, axis and positive angle in radians of an open circular arc.</summary>
    public sealed record Arc(Coordinate3 Start, Coordinate3 Center, Coordinate3 Axis, double AngleRadians) : MemberPathSegmentRecord;
}

/// <summary>A portable path piece with its terminal points, travel tangents, and exact sweep geometry.</summary>
public readonly record struct MemberPathPieceRecord(Coordinate3 Start, Coordinate3 End, Coordinate3 StartTangent,
    Coordinate3 EndTangent, MemberPathSegmentRecord Segment);
