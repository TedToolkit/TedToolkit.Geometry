// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts named profile outlines in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Constructs source-coordinate outlines for centered interchange sections.</summary>
public static class FacetSectionOutlines
{
    /// <summary>Creates a rectangle with a uniform inset measured from its original sides.</summary>
    public static ImmutableArray<Point2d> Rectangle(double width, double height, double inset = 0)
    {
        var left = -width / 2 + inset;
        var right = width / 2 - inset;
        var bottom = -height / 2 + inset;
        var top = height / 2 - inset;
        return [new(left, bottom), new(right, bottom), new(right, top), new(left, top)];
    }

    /// <summary>Creates a circular outline without a repeated closing coordinate.</summary>
    /// <param name="radius">The circle radius in source units.</param>
    /// <param name="sides">The number of outline points, between 3 and 65,535.</param>
    public static ImmutableArray<Point2d> Circle(double radius, int sides)
    {
        if (sides < 3 || sides > ushort.MaxValue)
            return [];
        var points = ImmutableArray.CreateBuilder<Point2d>(sides);
        for (var i = 0; i < sides; i++)
        {
            var (sin, cos) = Math.SinCos((double)i / sides * Math.Tau);
            points.Add(new(radius * cos, radius * sin));
        }
        return points.MoveToImmutable();
    }

    /// <summary>Creates a concentric inner ring using the outer outline's sampling positions.</summary>
    /// <param name="outer">The sampled circle centered at the origin.</param>
    /// <param name="radius">The nonzero radius of the outer ring.</param>
    /// <param name="wall">The radial difference between the outer and inner boundaries.</param>
    public static ImmutableArray<Point2d> InnerCircle(ReadOnlySpan<Point2d> outer, double radius, double wall)
    {
        var points = ImmutableArray.CreateBuilder<Point2d>(outer.Length);
        var inner = radius - wall;
        foreach (var point in outer)
            points.Add(new(point.X * inner / radius, point.Y * inner / radius));
        return points.MoveToImmutable();
    }

    /// <summary>Creates the centered I-section outline with square corners.</summary>
    public static ImmutableArray<Point2d> ISection(double width, double depth, double webThickness, double flangeThickness)
    {
        var (w, d, web) = (width / 2, depth / 2, webThickness / 2);
        var (bottom, top) = (-d + flangeThickness, d - flangeThickness);
        return [new(-w, -d), new(w, -d), new(w, bottom), new(web, bottom), new(web, top), new(w, top),
            new(w, d), new(-w, d), new(-w, top), new(-web, top), new(-web, bottom), new(-w, bottom)];
    }

    /// <summary>Creates the centered lipped channel with its web on the left and opening toward positive X.</summary>
    /// <param name="depth">The full section height.</param>
    /// <param name="width">The full section width.</param>
    /// <param name="thickness">The common material thickness.</param>
    /// <param name="lipDepth">The lip depth, raised to the material thickness when smaller.</param>
    public static ImmutableArray<Point2d> LippedChannel(double depth, double width, double thickness, double lipDepth)
    {
        var (d, w, lip) = (depth / 2, width / 2, double.MaxNumber(lipDepth, thickness));
        return [new(-w, -d), new(w, -d), new(w, -d + lip), new(w - thickness, -d + lip),
            new(w - thickness, -d + thickness), new(-w + thickness, -d + thickness),
            new(-w + thickness, d - thickness), new(w - thickness, d - thickness), new(w - thickness, d - lip),
            new(w, d - lip), new(w, d), new(-w, d)];
    }

    /// <summary>Creates the centered plain channel opening toward positive X.</summary>
    public static ImmutableArray<Point2d> Channel(double depth, double width, double webThickness, double flangeThickness)
    {
        var (d, w) = (depth / 2, width / 2);
        return [new(-w, -d), new(w, -d), new(w, -d + flangeThickness), new(-w + webThickness, -d + flangeThickness),
            new(-w + webThickness, d - flangeThickness), new(w, d - flangeThickness), new(w, d), new(-w, d)];
    }
}
