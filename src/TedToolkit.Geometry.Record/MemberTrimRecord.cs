using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The portable straight member and its local section bounds.</summary>
public readonly record struct StraightMemberRecord(FrameRecord Section, Coordinate3 Direction, double Length, Coordinate2 Min, Coordinate2 Max);

/// <summary>The optional outward cut planes at the start and end.</summary>
public readonly record struct MemberEndPlanesRecord(FrameRecord? Start, FrameRecord? End);

/// <summary>The original centerline point and the two longitudinal crossings.</summary>
public readonly record struct MemberTrimAxisRecord(Coordinate3 Center, double Start, double End, double Length);

/// <summary>The extrusion limits and the flags indicating which ends require a slanted cut.</summary>
public readonly record struct MemberTrimExtentRecord(double From, double To, bool CutStart, bool CutEnd);

/// <summary>A point and outward unit normal of a cut plane.</summary>
public readonly record struct MemberCutPlaneRecord(Coordinate3 Origin, Coordinate3 Normal);

/// <summary>The cuts assigned to the start and end by a trim request.</summary>
public readonly record struct MemberTrimCutsRecord(MemberCutPlaneRecord? Start, MemberCutPlaneRecord? End);

/// <summary>The end to move in a portable trim or run-on request.</summary>
public enum MemberEndRecord
{
    /// <summary>The nearer end.</summary>
    Nearer,
    /// <summary>The original start.</summary>
    Start,
    /// <summary>The original end.</summary>
    End,
}

/// <summary>The target member's side in its local section frame.</summary>
public enum MemberSideRecord
{
    /// <summary>The positive X side.</summary>
    Right,
    /// <summary>The negative X side.</summary>
    Left,
    /// <summary>The positive Y side.</summary>
    Top,
    /// <summary>The negative Y side.</summary>
    Bottom,
}

/// <summary>The extension cut and two material witnesses for identifying the result of a cope.</summary>
public readonly record struct MemberRunOnRecord(MemberEndRecord End, MemberCutPlaneRecord Cut, Coordinate3 Keep, Coordinate3 Past);

/// <summary>A portable target for a straight member trim.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(MemberTrimTargetRecord.Member), "member")]
[JsonDerivedType(typeof(MemberTrimTargetRecord.Plane), "plane")]
[JsonDerivedType(typeof(MemberTrimTargetRecord.Point), "point")]
[JsonDerivedType(typeof(MemberTrimTargetRecord.Line), "line")]
public abstract record MemberTrimTargetRecord
{
    /// <summary>Butts against a target member's requested side, or chooses the side automatically.</summary>
    public sealed record Member(StraightMemberRecord Stock, MemberEndPlanesRecord Ends, MemberSideRecord? Side = null) : MemberTrimTargetRecord;
    /// <summary>Trims to a plane.</summary>
    public sealed record Plane(FrameRecord Frame) : MemberTrimTargetRecord;
    /// <summary>Makes a square cut through a point.</summary>
    public sealed record Point(Coordinate3 Position) : MemberTrimTargetRecord;
    /// <summary>Makes the closest-to-square cut through a supporting line.</summary>
    public sealed record Line(Coordinate3 Position, Coordinate3 Direction) : MemberTrimTargetRecord;
}
