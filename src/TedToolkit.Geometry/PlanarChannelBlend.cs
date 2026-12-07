// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex toe blends in close_beside, two_level_blend and arc_about in prism/fill.rs.

namespace TedToolkit.Geometry;

internal static class PlanarChannelBlend
{
    internal static PlanarProfileSegment[]? Create(Point2d start, Point2d end, double height, double overlap,
        Vector2d? toeDirection)
    {
        // The closure is built facing out and then traversed counterclockwise around the material.
        var chord = start.OffsetFrom(end);
        var half = .5 * chord.Length;
        var along = chord * (.5 / half);
        var outward = new Vector2d(-along.Y, along.X);
        var middle = end.Along(chord, .5);
        var reach = half + overlap;
        var radiusSum = (reach * reach + height * height) / (2 * height);
        var crestRadius = half * radiusSum / reach;
        var crestCenter = middle.Along(outward, height - crestRadius);
        var top = middle.Along(outward, height);
        Toe first;
        Toe second;
        if (toeDirection is { } direction)
        {
            var sideNormal = new Vector2d(-direction.Y, direction.X);
            if (BlendAt(end.Along(direction, -overlap), sideNormal) is not { } firstLevel ||
                BlendAt(start.Along(direction, overlap), sideNormal) is not { } secondLevel)
                return null;
            first = firstLevel;
            second = secondLevel;
        }
        else
        {
            var blendRadius = radiusSum - crestRadius;
            first = LevelToe(-reach, blendRadius);
            second = LevelToe(reach, blendRadius);
        }
        if (ArcOver(second.Center, second.FlatEnd, second.Inflection, false) is not { } right ||
            ArcOver(crestCenter, second.Inflection, first.Inflection, true) is not { } crest ||
            ArcOver(first.Center, first.Inflection, first.FlatEnd, false) is not { } left)
            return null;
        return [new ProfileLine(start, second.FlatEnd), right, crest, left, new ProfileLine(first.FlatEnd, end)];

        Toe LevelToe(double abscissa, double radius)
        {
            var flatEnd = middle.Along(along, abscissa);
            var center = flatEnd.Along(outward, radius);
            var inflection = crestCenter.Along(center.OffsetFrom(crestCenter), crestRadius / radiusSum);
            return new(center, inflection, flatEnd);
        }

        Toe? BlendAt(Point2d flatEnd, Vector2d sideNormal)
        {
            // Measure the tangent circle from the crest instead of subtracting nearly equal large radii.
            var offset = flatEnd.OffsetFrom(top);
            var tilt = sideNormal - outward;
            var power = offset.Dot(offset) + 2 * crestRadius * outward.Dot(offset);
            var reachToSide = .5 * crestRadius * tilt.Dot(tilt) - sideNormal.Dot(offset);
            var radius = power / (2 * reachToSide);
            if (!(radius > 0 && double.IsFinite(radius)))
                return null;
            var inflection = top.Along(offset + tilt * radius, crestRadius / (crestRadius + radius));
            return new(flatEnd.Along(sideNormal, radius), inflection, flatEnd);
        }
    }

    private readonly record struct Toe(Point2d Center, Point2d Inflection, Point2d FlatEnd);

    private static ProfileArc? ArcOver(Point2d center, Point2d start, Point2d end, bool counterclockwise)
    {
        var a = start.OffsetFrom(center);
        var b = end.OffsetFrom(center);
        var sweep = CellGridPiece.PositiveAngle(Math.Atan2(b.Y, b.X) - Math.Atan2(a.Y, a.X));
        if (!counterclockwise && sweep != 0)
            sweep -= Math.Tau;
        if (Math.Abs(sweep) > Math.PI * (1 + CertifiedGeometry.Gamma(8)))
            return null;
        var bulge = Math.Tan(.25 * Math.Clamp(sweep, -Math.PI, Math.PI));
        return PlanarGeometry.ReadBulgedArc(new(start, bulge), end);
    }
}
