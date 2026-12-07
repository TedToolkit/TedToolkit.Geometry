// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable geometry contracts in solidcore-record/src/shaft_spline.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The tooth profile requested for a portable shaft spline plan.</summary>
public enum ShaftSplineFormRecord
{
    /// <summary>Involute flanks.</summary>
    Involute,
    /// <summary>Parallel straight flanks.</summary>
    Straight,
    /// <summary>Straight flanks meeting at an included angle.</summary>
    Serration,
}

/// <summary>The new parts requested by a spline plan.</summary>
public enum ShaftSplineTargetRecord
{
    /// <summary>The shaft.</summary>
    Shaft,
    /// <summary>The hub.</summary>
    Hub,
    /// <summary>The shaft and its hub.</summary>
    Both,
}

/// <summary>The treatment requested for the corners of a straight-sided or serrated tooth.</summary>
public enum ShaftSplineTipRecord
{
    /// <summary>A sharp corner.</summary>
    Plain,
    /// <summary>A chamfer with its setback along the flank.</summary>
    Chamfer,
    /// <summary>A circular round.</summary>
    Round,
}

/// <summary>The key form of an otherwise repeating shaft spline.</summary>
public enum MasterSplineFormRecord
{
    /// <summary>A tooth removed from the shaft and its corresponding space filled in the hub.</summary>
    ToothLeftOut,
    /// <summary>A space filled in the shaft and its corresponding tooth removed in the hub.</summary>
    WideTooth,
}

/// <summary>A requested end chamfer defined by an axial setback and an optional radial setback or angle.</summary>
public readonly record struct ShaftSplineChamferParametersRecord(double? AxialSetback = null, double? RadialSetback = null,
    double? AngleDegrees = null);

/// <summary>Portable input to shaft spline planning.</summary>
/// <remarks>Linear dimensions use millimetres and angles use degrees. Unspecified optional inputs retain the planner's defaults.</remarks>
public sealed record ShaftSplineParametersRecord
{
    /// <summary>The flank construction.</summary>
    public ShaftSplineFormRecord Form { get; init; }
    /// <summary>The parts requested for a new build.</summary>
    public ShaftSplineTargetRecord Target { get; init; }
    /// <summary>The original number of teeth.</summary>
    public int ToothCount { get; init; }
    /// <summary>The axial length of the spline.</summary>
    public double Length { get; init; }
    /// <summary>The pitch diameter divided by the tooth count.</summary>
    public double? Module { get; init; }
    /// <summary>The involute pressure angle in degrees.</summary>
    public double? PressureAngleDegrees { get; init; }
    /// <summary>The height of the involute shaft's teeth in modules.</summary>
    public double? Addendum { get; init; }
    /// <summary>The depth of the involute shaft's spaces in modules.</summary>
    public double? Dedendum { get; init; }
    /// <summary>The tool tip radius in modules.</summary>
    public double? RootFillet { get; init; }
    /// <summary>The involute profile shift in modules.</summary>
    public double? ProfileShift { get; init; }
    /// <summary>The amount removed from the pitch-circle tooth thickness.</summary>
    public double? Thinning { get; init; }
    /// <summary>The inward height of the involute hub's teeth in modules.</summary>
    public double? HubAddendum { get; init; }
    /// <summary>The gap beyond involute shaft tips.</summary>
    public double? TipClearance { get; init; }
    /// <summary>The minimum gap between the hub tips and the involute form circle.</summary>
    public double? FormClearance { get; init; }
    /// <summary>The diameter over straight or serrated shaft tips.</summary>
    public double? MajorDiameter { get; init; }
    /// <summary>The diameter at the bottom of straight or serrated tooth spaces.</summary>
    public double? MinorDiameter { get; init; }
    /// <summary>The width between parallel straight flanks.</summary>
    public double? ToothWidth { get; init; }
    /// <summary>The included angle of a serration's flanks in degrees.</summary>
    public double? FlankAngleDegrees { get; init; }
    /// <summary>The round radius at a straight or serrated shaft's roots.</summary>
    public double? RootRound { get; init; }
    /// <summary>The tip treatment of a straight or serrated shaft.</summary>
    public ShaftSplineTipRecord TipTreatment { get; init; }
    /// <summary>The setback of a tip chamfer or the radius of a tip round.</summary>
    public double? TipSize { get; init; }
    /// <summary>The gap at the major circle of a straight or serrated shaft.</summary>
    public double? MajorClearance { get; init; }
    /// <summary>The gap at the minor circle of a straight or serrated shaft.</summary>
    public double? MinorClearance { get; init; }
    /// <summary>The round radius at the inward tips of a straight or serrated hub.</summary>
    public double? HubTipRound { get; init; }
    /// <summary>The total pitch-circle clearance for involutes or the clearance at each straight flank.</summary>
    public double? SideClearance { get; init; }
    /// <summary>The round radius at the hub roots.</summary>
    public double? HubRootRound { get; init; }
    /// <summary>The outside diameter of a new hub.</summary>
    public double? HubDiameter { get; init; }
    /// <summary>The master spline, when the pair is keyed.</summary>
    public MasterSplineFormRecord? Master { get; init; }
    /// <summary>The signed angle of the master spline's center in degrees.</summary>
    public double? MasterAngleDegrees { get; init; }
    /// <summary>The diameter of the cutter that runs out of the shaft spaces.</summary>
    public double? CutterDiameter { get; init; }
    /// <summary>The requested shaft end chamfer.</summary>
    public ShaftSplineChamferParametersRecord EndChamfer { get; init; }
    /// <summary>The requested hub entry chamfer.</summary>
    public ShaftSplineChamferParametersRecord EntryChamfer { get; init; }
    /// <summary>Whether the caller is making or cutting the hub of an existing assembly.</summary>
    public bool WithHub { get; init; }
    /// <summary>Whether the caller is making or cutting the shaft of an existing assembly.</summary>
    public bool WithShaft { get; init; }
}

/// <summary>The role of a directed part of a tooth outline.</summary>
public enum ToothOutlineRoleRecord
{
    /// <summary>A working flank.</summary>
    Flank,
    /// <summary>A round joining a flank to the root.</summary>
    Fillet,
    /// <summary>The tooth top or a corner at its tip.</summary>
    Tip,
    /// <summary>The bottom of a tooth space.</summary>
    Root,
}

/// <summary>A portable geometrical piece of a tooth outline and its role.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(ToothOutlinePieceRecord.Line), "line")]
[JsonDerivedType(typeof(ToothOutlinePieceRecord.Arc), "arc")]
[JsonDerivedType(typeof(ToothOutlinePieceRecord.Polyline), "polyline")]
[JsonDerivedType(typeof(ToothOutlinePieceRecord.Spline), "spline")]
public abstract record ToothOutlinePieceRecord(ToothOutlineRoleRecord Role)
{
    /// <summary>A directed straight line.</summary>
    public sealed record Line(Coordinate2 Start, Coordinate2 End, ToothOutlineRoleRecord Role) : ToothOutlinePieceRecord(Role);

    /// <summary>A circle center, radius and directed angular interval in radians.</summary>
    public sealed record Arc(Coordinate2 Center, double Radius, double StartAngleRadians, double SweepRadians,
        ToothOutlineRoleRecord Role) : ToothOutlinePieceRecord(Role);

    /// <summary>A sampled curve stored as its ordered points.</summary>
    public sealed record Polyline(ImmutableArray<Coordinate2> Points, ToothOutlineRoleRecord Role) : ToothOutlinePieceRecord(Role);

    /// <summary>A polynomial B-spline stored as ordered controls and expanded knots.</summary>
    public sealed record Spline(int Degree, ImmutableArray<double> Knots, ImmutableArray<Coordinate2> Controls,
        ToothOutlineRoleRecord Role) : ToothOutlinePieceRecord(Role);
}

/// <summary>A tooth's directed pieces, pitch and radial bounds. A single repeat can describe an entire keyed outline.</summary>
public sealed record ToothOutlineRecord(int ToothCount, double PitchRadians, ImmutableArray<ToothOutlinePieceRecord> Pieces,
    double Tolerance, double MinimumRadius, double MaximumRadius);

/// <summary>A concentric master spline replacement period measured in radians.</summary>
public readonly record struct MasterSplineArcRecord(double Radius, double StartAngleRadians, double EndAngleRadians);

/// <summary>The angular placement of a master spline and its replacement arcs on both parts.</summary>
public sealed record MasterSplinePlacementRecord(int ToothIndex, double RotationRadians, double MiddleRadians,
    MasterSplineArcRecord ShaftArc, MasterSplineArcRecord HubArc, MasterSplineArcRecord HubArcOnShaft);

/// <summary>The measured dimensions and assembly characteristics of a planned shaft and hub.</summary>
public sealed record ShaftSplineDimensionsRecord(int ToothCount, double ShaftMajorDiameter, double ShaftMinorDiameter,
    double HubMajorDiameter, double HubMinorDiameter, double? PitchDiameter, double? BaseDiameter, double? FormDiameter,
    bool? IsUndercut, double? SharpTipDiameter, double SideClearanceEach, double TipGap, double RootGap, double? FormGap,
    double TurningPlayDegrees, int AssemblyPositions, int? MasterToothIndex, double? MasterTurnDegrees, double? FlankTolerance);

/// <summary>The axial and radial sizes of a resolved shaft or hub chamfer.</summary>
public readonly record struct ShaftSplineChamferSizeRecord(double AxialSetback, double RadialSetback);

/// <summary>A tooth and its angle, where it still has a space of its own after it.</summary>
public readonly record struct ShaftSplineSpacedToothRecord(int ToothIndex, double AngleRadians);

/// <summary>The planned outlines, relative phase, dimensions and tool positions before solid construction.</summary>
public sealed record ShaftSplinePlanRecord(ToothOutlineRecord Shaft, ToothOutlineRecord Hub, double HubStartRadians,
    ShaftSplineDimensionsRecord Dimensions, MasterSplinePlacementRecord? Master, double ToothPitchRadians,
    double ReferenceToothAngleRadians, ShaftSplineChamferSizeRecord? EndChamfer, ShaftSplineChamferSizeRecord? EntryChamfer,
    double ShaftSeamRadians, double HubSeamRadians, ImmutableArray<ShaftSplineSpacedToothRecord> SpacedTeeth);
