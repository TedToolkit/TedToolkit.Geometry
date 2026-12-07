// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric inputs and results in solidcore/src/teeth/shaft_spline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The tooth construction of a shaft spline.</summary>
public enum ShaftSplineForm
{
    /// <summary>Involute flanks formed by a rack.</summary>
    Involute,
    /// <summary>Parallel flanks with constant tooth width.</summary>
    Straight,
    /// <summary>Straight flanks at an included angle.</summary>
    Serration,
}

/// <summary>The parts to make from a shaft spline plan.</summary>
public enum ShaftSplineTarget
{
    /// <summary>The shaft.</summary>
    Shaft,
    /// <summary>The hub.</summary>
    Hub,
    /// <summary>Both the shaft and its hub.</summary>
    Both,
}

/// <summary>The requested setbacks of a tooth-end or bore-entry chamfer.</summary>
/// <param name="AxialSetback">The setback along the round face, in millimetres.</param>
/// <param name="RadialSetback">The optional setback across the end, in millimetres.</param>
/// <param name="AngleDegrees">The optional angle to the round face. If both shape values are absent, the angle is 45 degrees.</param>
public readonly record struct ShaftSplineChamferParameters(double? AxialSetback = null, double? RadialSetback = null, double? AngleDegrees = null);

/// <summary>The dimensions and choices used to plan a splined shaft and its mating hub.</summary>
/// <remarks>Unless a property specifies modules or degrees, dimensions are in millimetres. Only the inputs applicable to the selected tooth form are read.</remarks>
public sealed record ShaftSplineParameters
{
    /// <summary>The construction of the tooth flanks.</summary>
    public ShaftSplineForm Form { get; init; }
    /// <summary>Which parts are being made.</summary>
    public ShaftSplineTarget Target { get; init; }
    /// <summary>The original number of teeth.</summary>
    public int ToothCount { get; init; }
    /// <summary>The length of the teeth along the axis.</summary>
    public double Length { get; init; }
    /// <summary>The involute pitch diameter divided by the tooth count.</summary>
    public double? Module { get; init; }
    /// <summary>The involute pressure angle in degrees. The default is 30.</summary>
    public double? PressureAngleDegrees { get; init; }
    /// <summary>The shaft tooth height above the involute pitch circle in modules. The default is 0.5.</summary>
    public double? Addendum { get; init; }
    /// <summary>The shaft space depth below the involute pitch circle in modules. The default is 0.85.</summary>
    public double? Dedendum { get; init; }
    /// <summary>The involute cutting tool tip radius in modules. The default is 0.4.</summary>
    public double? RootFillet { get; init; }
    /// <summary>The involute profile shift in modules.</summary>
    public double? ProfileShift { get; init; }
    /// <summary>The involute flank thinning along the pitch circle.</summary>
    public double? Thinning { get; init; }
    /// <summary>The inward height of an involute hub tooth in modules. The default is 0.5.</summary>
    public double? HubAddendum { get; init; }
    /// <summary>The gap beyond the involute shaft tips.</summary>
    public double? TipClearance { get; init; }
    /// <summary>The minimum clearance of the inward tips from the start of the shaft fillets.</summary>
    public double? FormClearance { get; init; }
    /// <summary>The diameter over straight or serrated shaft tips.</summary>
    public double? MajorDiameter { get; init; }
    /// <summary>The diameter at the bottom of straight or serrated tooth spaces.</summary>
    public double? MinorDiameter { get; init; }
    /// <summary>The straight-sided tooth width measured between its parallel flanks.</summary>
    public double? ToothWidth { get; init; }
    /// <summary>The included serration flank angle in degrees. The default is 90.</summary>
    public double? FlankAngleDegrees { get; init; }
    /// <summary>The root round radius on a straight-sided or serrated shaft.</summary>
    public double? RootRound { get; init; }
    /// <summary>The tip treatment of a straight-sided or serrated shaft.</summary>
    public ToothTipFinish.Treatment TipTreatment { get; init; }
    /// <summary>The setback of a tip chamfer or radius of a tip round.</summary>
    public double? TipSize { get; init; }
    /// <summary>The gap at the major radius of a straight-sided or serrated shaft.</summary>
    public double? MajorClearance { get; init; }
    /// <summary>The gap at the minor radius of a straight-sided or serrated shaft.</summary>
    public double? MinorClearance { get; init; }
    /// <summary>The round radius at the inward tips of a straight-sided or serrated hub.</summary>
    public double? HubTipRound { get; init; }
    /// <summary>The total pitch-circle clearance for involutes or the normal clearance at each straight flank.</summary>
    public double? SideClearance { get; init; }
    /// <summary>The round radius at the roots of the hub teeth.</summary>
    public double? HubRootRound { get; init; }
    /// <summary>The outer diameter of a new hub.</summary>
    public double? HubDiameter { get; init; }
    /// <summary>The master spline form, if the pair is keyed.</summary>
    public MasterSplineForm? Master { get; init; }
    /// <summary>The signed angle of the centre of the key, in degrees. The default is zero.</summary>
    public double? MasterAngleDegrees { get; init; }
    /// <summary>The diameter of an optional cutter that runs out of the shaft spaces.</summary>
    public double? CutterDiameter { get; init; }
    /// <summary>The requested shaft end chamfer.</summary>
    public ShaftSplineChamferParameters EndChamfer { get; init; }
    /// <summary>The requested hub entry chamfer.</summary>
    public ShaftSplineChamferParameters EntryChamfer { get; init; }
}

/// <summary>The two setbacks of a resolved chamfer, in millimetres.</summary>
/// <param name="AxialSetback">The setback measured along the round face.</param>
/// <param name="RadialSetback">The setback measured across the end.</param>
public readonly record struct ShaftSplineChamferSize(double AxialSetback, double RadialSetback);

/// <summary>A tooth followed by a space in the shaft.</summary>
/// <param name="ToothIndex">The original zero-based tooth index.</param>
/// <param name="AngleRadians">The tooth's angular position about the shaft axis.</param>
public readonly record struct ShaftSplineSpacedTooth(int ToothIndex, double AngleRadians);

/// <summary>The measured dimensions and assembly characteristics of the planned pair.</summary>
public sealed record ShaftSplineDimensions
{
    /// <summary>The original tooth count.</summary>
    public int ToothCount { get; internal init; }
    /// <summary>The diameter over the shaft tips.</summary>
    public double ShaftMajorDiameter { get; internal init; }
    /// <summary>The diameter at the shaft roots.</summary>
    public double ShaftMinorDiameter { get; internal init; }
    /// <summary>The diameter at the roots of the hub teeth.</summary>
    public double HubMajorDiameter { get; internal init; }
    /// <summary>The diameter over the inward tips of the hub.</summary>
    public double HubMinorDiameter { get; internal init; }
    /// <summary>The involute pitch diameter, when applicable.</summary>
    public double? PitchDiameter { get; internal init; }
    /// <summary>The involute base diameter, when applicable.</summary>
    public double? BaseDiameter { get; internal init; }
    /// <summary>The diameter where the involute flanks begin, when applicable.</summary>
    public double? FormDiameter { get; internal init; }
    /// <summary>Whether the involute shaft is undercut, when applicable.</summary>
    public bool? IsUndercut { get; internal init; }
    /// <summary>The diameter where the extended serration flanks meet, when representable.</summary>
    public double? SharpTipDiameter { get; internal init; }
    /// <summary>The running clearance at each flank.</summary>
    public double SideClearanceEach { get; internal init; }
    /// <summary>The gap at the shaft tips.</summary>
    public double TipGap { get; internal init; }
    /// <summary>The gap at the shaft roots.</summary>
    public double RootGap { get; internal init; }
    /// <summary>The gap to the start of the involute shaft fillet, when applicable.</summary>
    public double? FormGap { get; internal init; }
    /// <summary>How far the hub turns on the shaft from centred before touching, in degrees.</summary>
    public double TurningPlayDegrees { get; internal init; }
    /// <summary>The number of assembly positions for one turn.</summary>
    public int AssemblyPositions { get; internal init; }
    /// <summary>The original tooth index used for the key, if the pair is keyed.</summary>
    public int? MasterToothIndex { get; internal init; }
    /// <summary>The change in phase applied to the entire pair when placing the master spline, in degrees.</summary>
    public double? MasterTurnDegrees { get; internal init; }
    /// <summary>The approximation allowance for fitted involute flanks and fillets.</summary>
    public double? FlankTolerance { get; internal init; }
}

/// <summary>The geometry and angular layout of a shaft and hub before forming a body.</summary>
/// <param name="Parameters">The request used to construct the plan.</param>
/// <param name="Pair">The final shaft and hub outlines, including the key when requested.</param>
/// <param name="Dimensions">The resulting dimensions and play.</param>
/// <param name="Master">The keyed placement and replacement arcs, when requested.</param>
/// <param name="ToothPitchRadians">The pitch of the original repeating teeth.</param>
/// <param name="ReferenceToothAngleRadians">The angle of a tooth that stands, opposite the key when present.</param>
/// <param name="HubArcOnShaft">The hub replacement arc expressed in the shaft's angular coordinates.</param>
/// <param name="EndChamfer">The shaft's resolved chamfer setbacks.</param>
/// <param name="EntryChamfer">The hub's resolved chamfer setbacks.</param>
/// <param name="ShaftSeamRadians">An angle in a shaft tooth space, where a tool seam can be hidden.</param>
/// <param name="HubSeamRadians">An angle in a hub tooth space, where a tool seam can be hidden.</param>
/// <param name="SpacedTeeth">The ordered teeth to use when generating space cutters.</param>
public sealed record ShaftSplinePlan(ShaftSplineParameters Parameters, ToothPair Pair, ShaftSplineDimensions Dimensions,
    MasterSplineResult? Master, double ToothPitchRadians, double ReferenceToothAngleRadians, MasterSplineArc? HubArcOnShaft,
    ShaftSplineChamferSize? EndChamfer, ShaftSplineChamferSize? EntryChamfer, double ShaftSeamRadians, double HubSeamRadians,
    ImmutableArray<ShaftSplineSpacedTooth> SpacedTeeth);
