// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts straight-sided spline and serration profiles in solidcore/src/teeth/straight.rs.

namespace TedToolkit.Geometry;

/// <summary>The condition that prevents constructing a straight-sided tooth profile.</summary>
public enum StraightToothRefusal
{
    /// <summary>The minor circle must be smaller than the major circle.</summary>
    MinorNotSmaller,
    /// <summary>The flank line misses a major or minor circle.</summary>
    FlankMissesCircles,
    /// <summary>The chamfer runs too far down the flank.</summary>
    ChamferTooLarge,
    /// <summary>The major corner round does not fit between the flank and its circle.</summary>
    MajorRoundTooLarge,
    /// <summary>The minor corner round cannot meet the flank and its circle.</summary>
    MinorRoundTooLarge,
    /// <summary>The shaft's tip corners cross within a tooth.</summary>
    TipCornersMeet,
    /// <summary>Adjacent shaft teeth overlap at their roots.</summary>
    TeethMeetAtRoot,
    /// <summary>The rounds at the bottom of a hub space cross.</summary>
    HubRootRoundsMeet,
    /// <summary>The tip of a hub tooth is too narrow to form.</summary>
    HubTeethTooNarrow,
    /// <summary>The corners overlap along the flank.</summary>
    NoStraightFlank,
    /// <summary>The minor clearance reaches the shaft major circle.</summary>
    MinorClearanceTooLarge,
    /// <summary>A hub root corner would violate the requested separation from the shaft tip.</summary>
    HubRootRoundsTooClose,
    /// <summary>A hub tip would violate the requested separation from the shaft root.</summary>
    HubTipsTooClose,
    /// <summary>The represented flank angle is too small for the flank lines to meet.</summary>
    FlanksParallel,
    /// <summary>The extended serration flanks meet beyond the supported geometric extent.</summary>
    SharpTipTooFar,
    /// <summary>The fitted outlines do not meet within a tooth pitch.</summary>
    TurnsFreely,
}

/// <summary>A failed geometric check while laying out a straight-sided spline or serration.</summary>
public sealed class StraightToothException : InvalidOperationException
{
    internal StraightToothException(StraightToothRefusal reason) : base($"The tooth profile could not be built ({reason}).") => Reason = reason;

    /// <summary>The geometric check that failed.</summary>
    public StraightToothRefusal Reason { get; }
}

/// <summary>The treatment of the corner at the major circle of a shaft tooth.</summary>
public readonly record struct ToothTipFinish
{
    /// <summary>The kind of corner treatment applied at the major circle.</summary>
    public enum Treatment
    {
        /// <summary>Leaves a sharp corner.</summary>
        Plain,
        /// <summary>Cuts the corner with a 45-degree chamfer.</summary>
        Chamfer,
        /// <summary>Rounds the corner with a circular arc.</summary>
        Round,
    }

    private ToothTipFinish(Treatment kind, double size) => (Kind, Size) = (kind, size);

    /// <summary>Leaves the corner where the flank meets the major circle.</summary>
    public static ToothTipFinish Plain => default;

    /// <summary>Cuts the corner at 45 degrees to the flank, starting the specified distance down the flank in millimetres.</summary>
    public static ToothTipFinish Chamfer(double size) => new(Treatment.Chamfer, size);

    /// <summary>Rounds the corner with the specified radius in millimetres.</summary>
    public static ToothTipFinish Round(double radius) => new(Treatment.Round, radius);

    /// <summary>Gets the treatment requested for the corner.</summary>
    public Treatment Kind { get; }

    /// <summary>Gets the chamfer setback or round radius in millimetres. A sharp corner has size zero.</summary>
    public double Size { get; }

    internal ToothTipFinish Checked() => StraightToothProfile.CheckLength(Size, nameof(Size), allowZero: true) == 0 ? Plain : this;
}

/// <summary>A shaft with straight flanks parallel to each tooth's centreline.</summary>
/// <param name="ToothCount">The number of teeth from 2 through 2,000.</param>
/// <param name="MajorDiameter">The diameter over the tooth tips, in millimetres.</param>
/// <param name="MinorDiameter">The diameter at the roots, in millimetres.</param>
/// <param name="ToothWidth">The distance between the parallel flanks of a tooth, in millimetres.</param>
/// <param name="RootRoundRadius">The round radius at the roots, in millimetres. Zero leaves sharp corners.</param>
/// <param name="TipFinish">The treatment of the tooth tip corners.</param>
public readonly record struct StraightSplineShaftProfile(int ToothCount, double MajorDiameter, double MinorDiameter, double ToothWidth,
    double RootRoundRadius, ToothTipFinish TipFinish)
{
    /// <summary>Creates the shaft outline with exact circular arcs and straight lines.</summary>
    /// <param name="tolerance">The chord tolerance for sampling the outline, in millimetres.</param>
    public ToothOutline CreateOutline(double tolerance) => GetProfile().CreateOutline(tolerance);

    internal StraightToothProfile GetProfile()
    {
        var (major, minor) = StraightToothProfile.GetRadii(ToothCount, MajorDiameter, MinorDiameter);
        var half = StraightToothProfile.CheckLength(ToothWidth, nameof(ToothWidth)) / 2;
        return new(ToothCount, new(0, 1), half, major, minor, TipFinish.Checked(),
            StraightToothProfile.CheckLength(RootRoundRadius, nameof(RootRoundRadius), allowZero: true), IsHub: false);
    }
}

/// <summary>A hub opening whose spaces have parallel flanks.</summary>
/// <param name="ToothCount">The number of spaces from 2 through 2,000.</param>
/// <param name="MajorDiameter">The diameter at the bottom of the spaces, in millimetres.</param>
/// <param name="MinorDiameter">The diameter over the hub's inward tips, in millimetres.</param>
/// <param name="SpaceWidth">The distance between the parallel flanks of a space, in millimetres.</param>
/// <param name="RootRoundRadius">The corner radius at the bottom of the spaces, in millimetres.</param>
/// <param name="TipRoundRadius">The corner radius at the inward tips, in millimetres.</param>
public readonly record struct StraightSplineHubProfile(int ToothCount, double MajorDiameter, double MinorDiameter, double SpaceWidth,
    double RootRoundRadius, double TipRoundRadius)
{
    /// <summary>Creates the outline of the hub's opening with exact circular arcs and straight lines.</summary>
    /// <param name="tolerance">The chord tolerance for sampling the outline, in millimetres.</param>
    public ToothOutline CreateOutline(double tolerance)
    {
        var (major, minor) = StraightToothProfile.GetRadii(ToothCount, MajorDiameter, MinorDiameter);
        var half = StraightToothProfile.CheckLength(SpaceWidth, nameof(SpaceWidth)) / 2;
        var profile = new StraightToothProfile(ToothCount, new(0, 1), half, major, minor, ToothTipFinish.Round(RootRoundRadius).Checked(),
            StraightToothProfile.CheckLength(TipRoundRadius, nameof(TipRoundRadius), allowZero: true), IsHub: true);
        return profile.CreateOutline(tolerance);
    }
}

/// <summary>A shaft whose straight flanks converge toward the tip of each serration.</summary>
/// <param name="ToothCount">The number of teeth from 2 through 2,000.</param>
/// <param name="MajorDiameter">The diameter over the tooth tips, in millimetres.</param>
/// <param name="MinorDiameter">The diameter at the roots, in millimetres.</param>
/// <param name="FlankAngleDegrees">The included angle between the flanks, above zero and at most 170 degrees.</param>
/// <param name="TipFinish">The treatment of the tooth tip corners.</param>
/// <param name="RootRoundRadius">The round radius at the roots, in millimetres. Zero leaves sharp corners.</param>
public readonly record struct SerrationShaftProfile(int ToothCount, double MajorDiameter, double MinorDiameter, double FlankAngleDegrees,
    ToothTipFinish TipFinish, double RootRoundRadius)
{
    /// <summary>Creates the shaft outline with exact circular arcs and straight lines.</summary>
    /// <param name="tolerance">The chord tolerance for sampling the outline, in millimetres.</param>
    public ToothOutline CreateOutline(double tolerance) => GetProfile().CreateOutline(tolerance);

    /// <summary>Gets the radius where the extended flanks meet on the tooth centreline, in millimetres.</summary>
    public double GetSharpTipRadius()
    {
        var profile = GetProfile();
        _ = profile.LayOut();
        if (!(profile.Normal.X > 0))
            throw new StraightToothException(StraightToothRefusal.FlanksParallel);
        var radius = profile.Offset / profile.Normal.X;
        return double.IsFinite(radius) && radius <= ToothOutline.MaximumLength
            ? radius : throw new StraightToothException(StraightToothRefusal.SharpTipTooFar);
    }

    internal StraightToothProfile GetProfile()
    {
        var (major, minor) = StraightToothProfile.GetRadii(ToothCount, MajorDiameter, MinorDiameter);
        if (!(FlankAngleDegrees is > 0 and <= 170))
            throw new ArgumentOutOfRangeException(nameof(FlankAngleDegrees));
        var (sine, cosine) = Math.SinCos(double.DegreesToRadians(FlankAngleDegrees) / 2);
        var normal = new Vector2d(sine, cosine);
        var (quarterSine, quarterCosine) = Math.SinCos(Math.PI / (2 * ToothCount));
        var mean = (major + minor) / 2;
        var offset = normal.Dot(new(mean * quarterCosine, mean * quarterSine));
        return new(ToothCount, normal, offset, major, minor, TipFinish.Checked(),
            StraightToothProfile.CheckLength(RootRoundRadius, nameof(RootRoundRadius), allowZero: true), IsHub: false);
    }
}

/// <summary>The opening of a hub whose serrated flanks are derived from its shaft.</summary>
/// <param name="Shaft">The shaft profile that the hub fits.</param>
/// <param name="Fit">The clearances and corner radii of the hub.</param>
public readonly record struct SerrationHubProfile(SerrationShaftProfile Shaft, StraightToothHubFit Fit)
{
    /// <summary>Creates the outline of the fitted hub's opening with exact circular arcs and straight lines.</summary>
    /// <param name="tolerance">The chord tolerance for sampling the outline, in millimetres.</param>
    public ToothOutline CreateOutline(double tolerance) => Fit.GetHubProfile(Shaft.GetProfile()).CreateOutline(tolerance);

    /// <summary>Gets the diameters at the roots and inward tips of the hub in millimetres.</summary>
    public (double MajorDiameter, double MinorDiameter) GetDiameters()
    {
        var profile = Fit.GetHubProfile(Shaft.GetProfile());
        return (2 * profile.Major, 2 * profile.Minor);
    }
}

/// <summary>The centred fit between a straight-flanked shaft and its hub.</summary>
/// <param name="SideClearance">The gap at each flank measured perpendicular to that flank, in millimetres.</param>
/// <param name="MajorClearance">The radial gap beyond the shaft major circle, in millimetres.</param>
/// <param name="MinorClearance">The radial gap beyond the shaft minor circle, in millimetres.</param>
/// <param name="HubRootRoundRadius">The radius of the rounds at the bottoms of the hub's spaces, in millimetres.</param>
/// <param name="HubTipRoundRadius">The radius of the rounds at the hub's inward tips, in millimetres.</param>
public readonly partial record struct StraightToothHubFit(double SideClearance, double MajorClearance, double MinorClearance,
    double HubRootRoundRadius, double HubTipRoundRadius)
{
    /// <summary>Derives a hub with parallel flanks that clears the shaft's tips, roots and flanks when centred.</summary>
    public StraightSplineHubProfile CreateHub(StraightSplineShaftProfile shaft)
    {
        var profile = GetHubProfile(shaft.GetProfile());
        return new(shaft.ToothCount, 2 * profile.Major, 2 * profile.Minor, 2 * profile.Offset, HubRootRoundRadius, HubTipRoundRadius);
    }

    /// <summary>Derives a hub with serrated spaces that clears the shaft's tips, roots and flanks when centred.</summary>
    public SerrationHubProfile CreateHub(SerrationShaftProfile shaft)
    {
        _ = GetHubProfile(shaft.GetProfile());
        return new(shaft, this);
    }

    /// <summary>Creates the exact shaft and hub outlines for a centred straight-sided spline pair.</summary>
    public ToothPair CreatePair(StraightSplineShaftProfile shaft, double tolerance) => CreatePair(shaft.GetProfile(), tolerance);

    /// <summary>Creates the exact shaft and hub outlines for a centred serration pair.</summary>
    public ToothPair CreatePair(SerrationShaftProfile shaft, double tolerance) => CreatePair(shaft.GetProfile(), tolerance);

    private ToothPair CreatePair(StraightToothProfile shaft, double tolerance)
    {
        var hub = GetHubProfile(shaft);
        var first = new ToothPart(shaft.CreateOutline(tolerance), ToothMaterialSide.Inside, default);
        var second = new ToothPart(hub.CreateOutline(tolerance), ToothMaterialSide.Outside, default);
        return new(first, second, 1, 0, shaft.Pitch);
    }

    internal StraightToothProfile GetHubProfile(StraightToothProfile shaft)
    {
        var source = shaft.LayOut();
        var side = StraightToothProfile.CheckLength(SideClearance, nameof(SideClearance), allowZero: true);
        var major = StraightToothProfile.CheckLength(MajorClearance, nameof(MajorClearance), allowZero: true);
        var minor = StraightToothProfile.CheckLength(MinorClearance, nameof(MinorClearance), allowZero: true);
        var root = StraightToothProfile.CheckLength(HubRootRoundRadius, nameof(HubRootRoundRadius), allowZero: true);
        var tip = StraightToothProfile.CheckLength(HubTipRoundRadius, nameof(HubTipRoundRadius), allowZero: true);
        var hub = new StraightToothProfile(shaft.Teeth, shaft.Normal, shaft.Offset + side, shaft.Major + major, shaft.Minor + minor,
            ToothTipFinish.Round(root).Checked(), tip, IsHub: true);
        if (!(hub.Minor < shaft.Major))
            throw new StraightToothException(StraightToothRefusal.MinorClearanceTooLarge);
        shaft.CheckCornerClearances(source, hub, hub.LayOut(), Math.Min(side, Math.Min(major, minor)));
        return hub;
    }
}
