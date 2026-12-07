// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's bead section validation and footprint in develop/bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The section of a bead and its two end ramps.</summary>
/// <param name="Depth">The height of the crown above its base face.</param>
/// <param name="Width">The width between the virtual sharp edges on the base face.</param>
/// <param name="FlankAngleRadians">The angle between a flank and the base face.</param>
/// <param name="BaseRadius">The inner radius of the bends at the base.</param>
/// <param name="CrownRadius">The inner radius of the bends at the crown.</param>
/// <param name="EndLength">The distance along a ramp between its virtual sharp edges.</param>
public readonly record struct SheetBeadSection(double Depth, double Width, double FlankAngleRadians,
    double BaseRadius, double CrownRadius, double EndLength);

/// <summary>A bead on a planar panel, expressed in the panel's chart.</summary>
/// <param name="Panel">The index of the panel where the bead is pressed.</param>
/// <param name="Start">The first end ramp's virtual sharp on the base face.</param>
/// <param name="End">The other end ramp's virtual sharp on the base face.</param>
/// <param name="FarSide">True when the bead stands out from the face a thickness into the sheet.</param>
/// <param name="Section">The shape of the sides and ramps.</param>
public readonly record struct SheetBead(int Panel, Point2d Start, Point2d End, bool FarSide, SheetBeadSection Section);

/// <summary>The reason a planar bead profile cannot be constructed.</summary>
public enum SheetBeadRefusal
{
    /// <summary>The profile was accepted.</summary>
    None,
    /// <summary>A dimension is nonfinite or thickness is nonpositive.</summary>
    NotFinite,
    /// <summary>The centerline has no usable length.</summary>
    NoLength,
    /// <summary>A depth, width or end length is nonpositive.</summary>
    NotPositive,
    /// <summary>The flank angle lies outside the supported open angle interval.</summary>
    Angle,
    /// <summary>An inner radius is too small.</summary>
    Radius,
    /// <summary>The shallowest bend rises too little to construct a face.</summary>
    GentleBend,
    /// <summary>The flank bends leave no straight flank at the specified depth.</summary>
    ShallowFlanks,
    /// <summary>The ramp bends leave no straight ramp at the specified depth.</summary>
    ShallowRamps,
    /// <summary>The section is too narrow to retain a crown.</summary>
    NoCrown,
    /// <summary>The centerline is too short to retain a crown between its ramps.</summary>
    TooShort,
    /// <summary>The given crown width is outside the interval from zero to the bead width, excluding the bead width.</summary>
    CrownWidth,
    /// <summary>The comparison outline's placement cannot be resolved.</summary>
    Undecided,
    /// <summary>The bead's panel cannot be placed in the requested sheet geometry.</summary>
    Unplaced,
    /// <summary>A crease between skin faces could not be approximated to its geometric tolerance.</summary>
    Crease,
}

/// <summary>A bead profile refusal with bounds or dimensions when the geometry supplies them.</summary>
/// <param name="Reason">The geometric check that failed.</param>
/// <param name="AngleRadians">The flank or ramp angle implicated in an angle, depth or crown refusal.</param>
/// <param name="RequiredSize">The minimum depth, width or length for a shallow flank, missing crown or short centerline.</param>
/// <param name="MeasuredRise">The actual rise for a gentle-bend refusal.</param>
/// <param name="MaximumDeviation">The measured maximum crease deviation for a crease refusal.</param>
public readonly record struct SheetBeadFailure(SheetBeadRefusal Reason, double? AngleRadians = null,
    double? RequiredSize = null, double? MeasuredRise = null, double? MaximumDeviation = null);

public static partial class SheetLayout
{
    private const double MinimumBeadRadius = 1e-3;
    private const double MinimumBeadRise = 1e-6;
    private const double MinimumBeadCrown = 1e-3;

    /// <summary>Gets the four counterclockwise corners that the bead occupies in its panel's chart.</summary>
    /// <param name="bead">The planar bead's section and centerline.</param>
    /// <param name="thickness">The thickness of the material.</param>
    /// <param name="footprint">Four corners on success, or an empty array on refusal.</param>
    /// <param name="failure">The failed geometric check and its known dimensions.</param>
    /// <returns>True when the section and centerline admit the required crown and ramps.</returns>
    public static bool TryGetBeadFootprint(SheetBead bead, double thickness, out ImmutableArray<Point2d> footprint,
        out SheetBeadFailure failure)
    {
        footprint = [];
        var delta = bead.End.OffsetFrom(bead.Start);
        var length = double.Hypot(delta.X, delta.Y);
        failure = CheckBeadSection(bead.Section, thickness, length, out var halfWidth, out var endExpansion);
        if (failure.Reason != SheetBeadRefusal.None)
            return false;
        var along = new Vector2d(delta.X / length, delta.Y / length);
        var across = new Vector2d(along.Y, -along.X);
        footprint = [Corner(-halfWidth, -endExpansion), Corner(halfWidth, -endExpansion),
            Corner(halfWidth, length + endExpansion), Corner(-halfWidth, length + endExpansion)];
        return true;

        Point2d Corner(double x, double y) => bead.Start.Along(across, x).Along(along, y);
    }

    /// <summary>Gets the flank angle of a bead that retains the requested crown width.</summary>
    /// <param name="depth">The signed rise from the base face to the crown.</param>
    /// <param name="width">The width between the virtual sharp edges on the base face.</param>
    /// <param name="crownWidth">The crown width in the interval from zero to the bead width, excluding the bead width.</param>
    /// <param name="angleRadians">The angle in radians on success, or zero on refusal.</param>
    /// <param name="refusal">The failed geometric check.</param>
    /// <returns>True when all inputs are finite and the crown width is in range.</returns>
    public static bool TryGetBeadFlankAngle(double depth, double width, double crownWidth, out double angleRadians,
        out SheetBeadRefusal refusal)
    {
        angleRadians = 0;
        refusal = SheetBeadRefusal.NotFinite;
        if (!double.IsFinite(depth) || !double.IsFinite(width) || !double.IsFinite(crownWidth))
            return false;
        refusal = SheetBeadRefusal.CrownWidth;
        if (!(crownWidth >= 0 && crownWidth < width))
            return false;
        angleRadians = Math.Atan(depth / ((width - crownWidth) / 2));
        refusal = SheetBeadRefusal.None;
        return true;
    }

    private static SheetBeadFailure CheckBeadSection(SheetBeadSection section, double thickness, double length,
        out double halfWidth, out double endExpansion)
    {
        halfWidth = 0;
        endExpansion = 0;
        var (depth, width, angle, baseRadius, crownRadius, endLength) = section;
        if (!(double.IsFinite(depth) && double.IsFinite(width) && double.IsFinite(angle) && double.IsFinite(baseRadius) &&
              double.IsFinite(crownRadius) && double.IsFinite(endLength) && double.IsFinite(length) &&
              double.IsFinite(thickness) && thickness > 0))
            return new(SheetBeadRefusal.NotFinite);
        if (length <= 1e-6)
            return new(SheetBeadRefusal.NoLength);
        if (!(depth > 0 && width > 0 && endLength > 0))
            return new(SheetBeadRefusal.NotPositive);
        if (!(angle > 1e-3 && angle < Math.PI / 2 - 1e-3))
            return new(SheetBeadRefusal.Angle, angle);
        if (!(baseRadius >= MinimumBeadRadius && crownRadius >= MinimumBeadRadius))
            return new(SheetBeadRefusal.Radius);
        var rampAngle = Math.Atan(depth / endLength);
        var smallestRise = Math.Min(baseRadius, crownRadius) * (1 - Math.Cos(Math.Min(angle, rampAngle)));
        if (smallestRise < MinimumBeadRise)
            return new(SheetBeadRefusal.GentleBend, MeasuredRise: smallestRise);
        var outerCrown = crownRadius + thickness;
        var minimumDepth = (baseRadius + outerCrown) * (1 - Math.Cos(angle)) + 1e-6;
        if (depth <= minimumDepth)
            return new(SheetBeadRefusal.ShallowFlanks, angle, minimumDepth);
        if (depth <= (baseRadius + outerCrown) * (1 - Math.Cos(rampAngle)) + 1e-6)
            return new(SheetBeadRefusal.ShallowRamps, rampAngle);
        var flankHalf = Math.Tan(angle / 2);
        var rampHalf = Math.Tan(rampAngle / 2);
        var flankRun = depth / Math.Tan(angle);
        if (width / 2 - flankRun - outerCrown * flankHalf < MinimumBeadCrown / 2)
            return new(SheetBeadRefusal.NoCrown, angle, 2 * (flankRun + outerCrown * flankHalf) + MinimumBeadCrown);
        var rampRun = endLength + outerCrown * rampHalf;
        if (length - 2 * rampRun < MinimumBeadCrown)
            return new(SheetBeadRefusal.TooShort, RequiredSize: 2 * rampRun + MinimumBeadCrown);
        halfWidth = width / 2 + baseRadius * flankHalf;
        endExpansion = baseRadius * rampHalf;
        return default;
    }
}
