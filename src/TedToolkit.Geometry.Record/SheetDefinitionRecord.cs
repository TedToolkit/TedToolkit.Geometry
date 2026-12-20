using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable sheet definition to be laid out in the plane.</summary>
public sealed record SheetDefinitionRecord(double Thickness, double KFactor, ImmutableArray<SheetPanelRecord> Panels,
    ImmutableArray<SheetJointRecord> Joints = default, ImmutableArray<SheetPanelCutRecord> Cuts = default)
{
    /// <summary>Gets the panel definitions in joint-reference order.</summary>
    public ImmutableArray<SheetPanelRecord> Panels { get; init; } = Panels.IsDefault ? [] : Panels;
    /// <summary>Gets the panel connections.</summary>
    public ImmutableArray<SheetJointRecord> Joints { get; init; } = Joints.IsDefault ? [] : Joints;
    /// <summary>Gets the cuts authored in neutral panel charts.</summary>
    public ImmutableArray<SheetPanelCutRecord> Cuts { get; init; } = Cuts.IsDefault ? [] : Cuts;
    /// <summary>Gets the corner reliefs specified at pairs of bends.</summary>
    public ImmutableArray<SheetCornerReliefRecord> Corners { get; init; } = [];
}

/// <summary>A panel name, its authored chart, and its material in that chart.</summary>
public sealed record SheetPanelRecord(string Name, SheetPanelSurfaceRecord Surface, PlanarProfileRegionRecord Region);

/// <summary>One indexed panel's anchor in authored coordinates.</summary>
public readonly record struct SheetJointAnchorRecord(int Panel, Coordinate2 Origin, Coordinate2 Direction);

/// <summary>A connection between two panel anchors.</summary>
public sealed record SheetJointRecord(SheetJointAnchorRecord First, SheetJointAnchorRecord Second, SheetConnectionRecord Connection);

/// <summary>The connection made between the anchor lines.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SheetConnectionRecord.Seam), "seam")]
[JsonDerivedType(typeof(SheetConnectionRecord.Bend), "bend")]
[JsonDerivedType(typeof(SheetConnectionRecord.Rip), "rip")]
public abstract record SheetConnectionRecord
{
    /// <summary>A tangent seam between panels.</summary>
    public sealed record Seam : SheetConnectionRecord;

    /// <summary>A rip with corresponding edge samples and turns in the two authored charts.</summary>
    /// <param name="FirstEdge">Edge samples in the first chart, in joint traversal order.</param>
    /// <param name="SecondEdge">Corresponding edge samples in the second chart.</param>
    /// <param name="TurnsRadians">The signed turns toward the sheet material.</param>
    /// <param name="Lap">The rule that determines each panel's cutback.</param>
    public sealed record Rip(ImmutableArray<Coordinate2> FirstEdge, ImmutableArray<Coordinate2> SecondEdge,
        ImmutableArray<double> TurnsRadians, SheetRipLapRecord Lap) : SheetConnectionRecord
    {
        /// <summary>Gets optional exact segments on the first side.</summary>
        public ImmutableArray<ProfileSegmentRecord> FirstCurves { get; init; } = [];

        /// <summary>Gets optional exact segments on the second side.</summary>
        public ImmutableArray<ProfileSegmentRecord> SecondCurves { get; init; } = [];
    }

    /// <summary>A bend with angle in radians, with its neutral location set by the sheet.</summary>
    public sealed record Bend(double AngleRadians, double InsideRadius, bool TowardMaterial, SheetBendDatumRecord Datum,
        SheetBendEndsRecord Near, SheetBendEndsRecord Far) : SheetConnectionRecord
    {
        /// <summary>Gets whether to trim the first panel beyond the bend ends.</summary>
        public bool TrimFirstTail { get; init; }
        /// <summary>Gets whether to trim the second panel beyond the bend ends.</summary>
        public bool TrimSecondTail { get; init; }
        /// <summary>Gets the start relief.</summary>
        public SheetBendReliefRecord? StartRelief { get; init; }
        /// <summary>Gets the end relief.</summary>
        public SheetBendReliefRecord? EndRelief { get; init; }
    }
}

/// <summary>The line represented by a bend's two anchors.</summary>
public enum SheetBendDatumRecord
{
    /// <summary>The virtual intersection of the panel supports.</summary>
    Sharp,
    /// <summary>The authored tangent lines.</summary>
    Tangent,
}

/// <summary>Coordinates along one of the bend's tangent lines.</summary>
public readonly record struct SheetBendEndsRecord(double Start, double End);

/// <summary>A portable relief at one end of a bend zone.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SheetBendReliefRecord.Notch), "notch")]
[JsonDerivedType(typeof(SheetBendReliefRecord.Outline), "outline")]
[JsonDerivedType(typeof(SheetBendReliefRecord.Slot), "slot")]
[JsonDerivedType(typeof(SheetBendReliefRecord.Obround), "obround")]
[JsonDerivedType(typeof(SheetBendReliefRecord.Tear), "tear")]
public abstract record SheetBendReliefRecord
{
    /// <summary>A notch that stops panel material at the tangent lines.</summary>
    public sealed record Notch : SheetBendReliefRecord;
    /// <summary>A free end following straight or curved panel outlines, including sides of holes.</summary>
    public sealed record Outline : SheetBendReliefRecord;
    /// <summary>A slot defined by its width along the joint and depth into the panel.</summary>
    public sealed record Slot(double Width, double Depth) : SheetBendReliefRecord;
    /// <summary>A slot with a semicircular inner end reaching the specified depth into the panel.</summary>
    public sealed record Obround(double Width, double Depth) : SheetBendReliefRecord;
    /// <summary>A torn end defined by a plane in the first bend anchor's frame.</summary>
    public sealed record Tear(Coordinate3 Normal, double Offset) : SheetBendReliefRecord;
}

/// <summary>The portable corner relief type.</summary>
public enum SheetCornerReliefKindRecord
{
    /// <summary>Use the bends' notched ends.</summary>
    Notch,
    /// <summary>Use the bends' torn ends.</summary>
    Tear,
    /// <summary>Make a round cut where the bends meet.</summary>
    Round,
    /// <summary>Make a four-sided cut aligned with the bends.</summary>
    Square,
}

/// <summary>A corner relief between two indexed joints.</summary>
public readonly record struct SheetCornerReliefRecord(int FirstJoint, int SecondJoint, SheetCornerReliefKindRecord Kind, double Size);

/// <summary>The source panel, joint, and position of an unrelieved slot request.</summary>
public readonly record struct UnrelievedSheetEndRecord(int Joint, int Panel, double Along);

/// <summary>A planar rotation stored as a cosine and sine, followed by its translation.</summary>
public readonly record struct RigidTransform2dRecord(double Cosine, double Sine, Coordinate2 Translation)
{
    /// <summary>Gets the transform that leaves the plane in place.</summary>
    public static RigidTransform2dRecord Identity => new(1, 0, default);
}

/// <summary>A prescribed position of one panel's neutral chart in the flat sheet.</summary>
public readonly record struct SheetPanelPlacementRecord(int Panel, RigidTransform2dRecord Transform);

/// <summary>A cut in one panel's neutral flat chart.</summary>
public sealed record SheetPanelCutRecord(int Panel, PlanarProfileRegionRecord Region);

/// <summary>A flat bend zone and its tangent lines.</summary>
public sealed record DevelopedSheetBendRecord(int Joint, int FirstPanel, int SecondPanel, PlanarProfileRegionRecord Region,
    ProfileLineRecord Near, ProfileLineRecord Far);

/// <summary>A panel trim attributable to one bend.</summary>
public sealed record DevelopedSheetTrimRecord(int Panel, int Joint, PlanarProfileRegionRecord Region, ProfileLineRecord Tangent);

/// <summary>A joint's positional and angular residual after layout.</summary>
public readonly record struct SheetJointMismatchRecord(int Joint, double Distance, double AngleRadians);

/// <summary>The flat geometry and panel provenance of a developed sheet.</summary>
public sealed record SheetDevelopmentRecord(ImmutableArray<RigidTransform2dRecord> Placements,
    ImmutableArray<DevelopedSheetPanelRecord?> Panels, ImmutableArray<ImmutableArray<int>> Pieces,
    ImmutableArray<DevelopedSheetBendRecord> Bends, ImmutableArray<DevelopedSheetTrimRecord> Trims,
    ImmutableArray<SheetJointMismatchRecord> LoopMismatches, ImmutableArray<PlanarProfileRegionRecord> Cuts)
{
    /// <summary>Gets the panel ends where a requested slot left material unrelieved.</summary>
    public ImmutableArray<UnrelievedSheetEndRecord> Unrelieved { get; init; } = [];
}
