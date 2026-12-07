// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric outline in SolidCore's develop/bead.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A bead's developed footprint, centerline and crown dimensions.</summary>
/// <param name="Footprint">The four counterclockwise corners in the flat sheet.</param>
/// <param name="Centerline">The developed line between the two ramp ends.</param>
/// <param name="CrownWidth">The width of the crown between its adjoining bends.</param>
/// <param name="CrownLength">The length of the crown between its end ramps.</param>
public sealed record DevelopedSheetBead(ImmutableArray<Point2d> Footprint, ProfileLine Centerline, double CrownWidth, double CrownLength);

public static partial class SheetLayout
{
    /// <summary>Maps a bead's footprint and centerline into the developed sheet.</summary>
    /// <param name="fold">The geometry of the folded sheet and its flat panel placements.</param>
    /// <param name="bead">The bead in its panel's authored chart.</param>
    /// <param name="thickness">The positive finite thickness of the sheet.</param>
    /// <param name="mirror">Whether to reflect the flat coordinates across the X axis.</param>
    /// <param name="developed">The flat outline and crown dimensions on success.</param>
    /// <param name="failure">Why the bead's geometry or placement was refused.</param>
    /// <returns>True when the bead section and placement can be evaluated.</returns>
    public static bool TryDevelopBead(SheetFold fold, SheetBead bead, double thickness, bool mirror,
        [NotNullWhen(true)] out DevelopedSheetBead? developed, out SheetBeadFailure failure)
    {
        developed = null;
        if (!TryGetBeadFootprint(bead, thickness, out var corners, out failure))
            return false;
        if ((uint)bead.Panel >= fold.PanelFrames.Length)
        {
            failure = new(SheetBeadRefusal.Unplaced);
            return false;
        }
        var (depth, width, angle, baseRadius, crownRadius, endLength) = bead.Section;
        var ramp = Math.Atan(depth / endLength);
        var length = bead.Start.DistanceTo(bead.End);
        var outerCrown = crownRadius + thickness;
        var crownWidth = width + 2 * baseRadius * Math.Tan(angle / 2) - 2 * Run(angle);
        var crownLength = length + 2 * baseRadius * Math.Tan(ramp / 2) - 2 * Run(ramp);
        try
        {
            var start = Flat(bead.Start);
            var end = Flat(bead.End);
            var footprint = mirror ? ImmutableArray.Create(Flat(corners[0]), Flat(corners[3]), Flat(corners[2]), Flat(corners[1])) :
                ImmutableArray.Create(Flat(corners[0]), Flat(corners[1]), Flat(corners[2]), Flat(corners[3]));
            developed = new(footprint, new(start, end), crownWidth, crownLength);
            return true;
        }
        catch (ArithmeticException)
        {
            failure = new(SheetBeadRefusal.Unplaced);
            return false;
        }

        double Run(double flankAngle)
        {
            var tangent = Math.Tan(flankAngle / 2);
            return baseRadius * tangent + depth / Math.Tan(flankAngle) + outerCrown * tangent;
        }

        Point2d Flat(Point2d authored)
        {
            var flat = fold.GetFlatPoint(bead.Panel, authored);
            if (!(double.IsFinite(flat.X) && double.IsFinite(flat.Y)))
                throw new ArithmeticException("The developed bead point is not finite.");
            return mirror ? new(flat.X, -flat.Y) : flat;
        }
    }
}
