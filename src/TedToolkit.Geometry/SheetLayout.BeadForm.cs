// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's spatial bead form assembly and placement. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    /// <summary>Builds the two formed skins of a planar sheet bead in the folded sheet.</summary>
    /// <param name="fold">The spatial fold and positions of the authored panel charts.</param>
    /// <param name="bead">The bead section and its position on a panel.</param>
    /// <param name="thickness">The positive finite sheet thickness.</param>
    /// <param name="form">The planar opening and the spatial skin faces on success.</param>
    /// <param name="failure">The failed geometry or placement check.</param>
    /// <returns>True when both skins and their crease boundaries can be constructed.</returns>
    public static bool TryBuildBeadForm(SheetFold fold, SheetBead bead, double thickness,
        [NotNullWhen(true)] out SheetBeadForm? form, out SheetBeadFailure failure)
    {
        form = null;
        var delta = bead.End.OffsetFrom(bead.Start);
        var length = double.Hypot(delta.X, delta.Y);
        failure = CheckBeadSection(bead.Section, thickness, length, out var halfWidth, out var endExpansion);
        if (failure.Reason != SheetBeadRefusal.None)
            return false;
        if ((uint)bead.Panel >= fold.PanelFrames.Length)
        {
            failure = new(SheetBeadRefusal.Unplaced);
            return false;
        }
        var along = new Vector2d(delta.X / length, delta.Y / length);
        var across = new Vector2d(along.Y, -along.X);
        try
        {
            var flatStart = ReadFlat(-halfWidth, -endExpansion);
            var flatLeftEnd = ReadFlat(-halfWidth, length + endExpansion);
            var flatRightEnd = ReadFlat(halfWidth, length + endExpansion);
            var flatRightStart = ReadFlat(halfWidth, -endExpansion);
            var flatCenter = ReadFlat(0, length / 2);
            var origin = OnFace(0, 0, 0);
            var x = OnFace(1, 0, 0).OffsetFrom(origin);
            var y = OnFace(0, 1, 0).OffsetFrom(origin);
            var up = origin.OffsetFrom(OnFace(0, 0, thickness));
            var negativeIsLeft = bead.FarSide != (x.Cross(y).Dot(up) < 0);
            var shape = new BeadFormGeometry(length, halfWidth, endExpansion, negativeIsLeft);
            var faceBuilder = ImmutableArray.CreateBuilder<SheetBeadFormFace>(26);
            var rampAngle = Math.Atan(bead.Section.Depth / bead.Section.EndLength);
            for (var skin = 0; skin < 2; skin++)
            {
                var raised = skin == 0;
                var flank = BeadSkinProfile.Create(bead.Section, thickness, bead.Section.FlankAngleRadians, raised);
                var ramp = BeadSkinProfile.Create(bead.Section, thickness, rampAngle, raised);
                if (!TryBuildBeadSkin(shape, flank, ramp, raised, raised != bead.FarSide, World, faceBuilder, out failure))
                    return false;
            }
            form = new([flatStart, flatLeftEnd, flatRightEnd, flatRightStart], flatCenter, faceBuilder.MoveToImmutable());
            return true;
        }
        catch (ArithmeticException)
        {
            failure = new(SheetBeadRefusal.Unplaced);
            return false;
        }

        Point2d InChart(double x, double y) => bead.Start.Along(across, x).Along(along, y);

        Point2d ReadFlat(double x, double y)
        {
            var flat = fold.GetFlatPoint(bead.Panel, InChart(x, y));
            return double.IsFinite(flat.X) && double.IsFinite(flat.Y)
                ? flat : throw new ArithmeticException("The developed bead point is not finite.");
        }

        Point3d OnFace(double x, double y, double depth)
        {
            var world = fold.EvaluatePanelSurface(bead.Panel, InChart(x, y), depth);
            return world.IsFinite ? world : throw new ArithmeticException("The spatial bead point is not finite.");
        }

        // The near skin points out of the panel along negative depth. Reverse its cross direction
        // to keep the bead's spatial frame right-handed on both sides of the sheet.
        Point3d World(Point3d local) => OnFace(bead.FarSide ? local.X : -local.X, local.Y,
            bead.FarSide ? thickness + local.Z : -local.Z);
    }
}
