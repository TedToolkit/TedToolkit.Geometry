// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/prism/profile/line_family/{clip,clip/circle,support}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class PlanarHatching
{
    /// <summary>The maximum number of line families in one clipping operation.</summary>
    public const int MaximumFamilyCount = 64;

    /// <summary>Clips ordered line families to a polygon, disk, or concentric annulus.</summary>
    /// <remarks>Polygon edges must join exactly. A circle uses one canonical full arc or two canonical
    /// semicircles meeting on the X axis through its center. Either traversal direction is accepted.
    /// An empty family span still validates the boundary. Marks follow family order and increasing
    /// signed line index, and dots require strict interior membership.</remarks>
    /// <exception cref="ArgumentException">A family or the region is invalid or unsupported.</exception>
    /// <exception cref="ArithmeticException">Contact or positive progress cannot be resolved in double precision.</exception>
    /// <exception cref="InvalidOperationException">Expansion exceeds a geometry or work limit.</exception>
    public static ImmutableArray<HatchMark> ClipLineFamilies(PlanarProfileRegion region,
        ReadOnlySpan<HatchLineFamily> families)
    {
        ArgumentNullException.ThrowIfNull(region);
        ValidateFamilies(families);
        return GenerateCore(ReadProfile(region), families);
    }

    /// <summary>Creates the filled dot as two counterclockwise semicircles meeting on the horizontal diameter.</summary>
    /// <returns>The exact disk boundary, or null when the diameter fails to advance on both sides of the center.</returns>
    public static PlanarProfileRegion? CreateDotProfile(Point2d center, double diameter) =>
        CreateDotRegion(center, diameter) is { } disk
            ? new(new([new ProfileArc(center, disk.Radius, 0, Math.PI),
                new ProfileArc(center, disk.Radius, Math.PI, Math.PI)]))
            : null;

    private static void ValidateFamilies(ReadOnlySpan<HatchLineFamily> families)
    {
        if (families.Length > MaximumFamilyCount)
            throw new ArgumentException("At most 64 line families can be clipped at once.", nameof(families));
        foreach (var family in families)
            family.Validate();
    }

    private static HatchRegion ReadProfile(PlanarProfileRegion region)
    {
        ArgumentNullException.ThrowIfNull(region.Outer);
        var holes = region.Holes.IsDefault ? [] : region.Holes;
        var circular = !region.Outer.Segments.IsEmpty && region.Outer.Segments[0] is ProfileArc;
        if (circular && holes.Length > 1)
            throw new ArgumentException("A circular hatch region supports at most one concentric hole.", nameof(region));
        if (holes.Length > HatchLimits.MaximumPieces / 3)
            throw new InvalidOperationException("The hatch region exceeds the boundary piece limit.");

        var pieceCount = region.Outer.Segments.Length;
        CheckPieceCount(pieceCount);
        foreach (var hole in holes)
        {
            ArgumentNullException.ThrowIfNull(hole);
            pieceCount += hole.Segments.Length;
            CheckPieceCount(pieceCount);
        }

        if (!circular)
            return new PolygonHatchRegion(ReadPolygonLoop(region.Outer), [.. holes.Select(ReadPolygonLoop)]);

        var outer = ReadCircle(region.Outer);
        if (holes.IsEmpty)
            return new CircularHatchRegion(outer.Center, outer.Radius);
        var inner = ReadCircle(holes[0]);
        if (outer.Center != inner.Center)
            throw new ArgumentException("A circular hatch hole must be concentric.", nameof(region));
        return new CircularHatchRegion(outer.Center, outer.Radius, inner.Radius);
    }

    private static void CheckPieceCount(int count)
    {
        if (count > HatchLimits.MaximumPieces)
            throw new InvalidOperationException("The hatch region exceeds the boundary piece limit.");
    }

    private static ImmutableArray<Point2d> ReadPolygonLoop(PlanarProfileLoop loop)
    {
        var segments = loop.Segments;
        if (segments.Length < 3)
            throw new ArgumentException("A hatch polygon loop needs at least three edges.");
        var points = ImmutableArray.CreateBuilder<Point2d>(segments.Length);
        for (var i = 0; i < segments.Length; i++)
        {
            if (segments[i] is not ProfileLine line || segments[(i + 1) % segments.Length] is not ProfileLine next)
                throw new ArgumentException("A hatch polygon boundary requires straight edges.");
            if (line.End != next.Start)
                throw new ArgumentException("A hatch polygon boundary must be exactly closed.");
            points.Add(line.Start);
        }
        return points.MoveToImmutable();
    }

    private static ProfileArc ReadCircle(PlanarProfileLoop loop)
    {
        // Evaluated trigonometric endpoints cannot certify the seam of a circle.
        var segments = loop.Segments;
        if (segments.Length == 1 && segments[0] is ProfileArc full &&
            ((full.StartAngleRadians == 0 && full.SweepRadians == Math.Tau) ||
             (full.StartAngleRadians == Math.Tau && full.SweepRadians == -Math.Tau)))
            return full;
        if (segments.Length == 2 && segments[0] is ProfileArc first && segments[1] is ProfileArc second &&
            first.Center == second.Center && first.Radius == second.Radius && first.SweepRadians == second.SweepRadians)
        {
            var a = Math.Min(first.StartAngleRadians, second.StartAngleRadians);
            var b = Math.Max(first.StartAngleRadians, second.StartAngleRadians);
            if ((first.SweepRadians == Math.PI && a == 0 && b == Math.PI) ||
                (first.SweepRadians == -Math.PI && a == Math.PI && b == Math.Tau))
                return first;
        }
        throw new ArgumentException("A circular hatch boundary requires a canonical full circle.");
    }
}
