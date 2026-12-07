// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/mid_sheet.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures portable thin walls and prepares planar mid-sheet material.</summary>
public static class MidSheetOperations
{
    /// <summary>Checks portable points against a slab, a drafted wall or a cylindrical shell.</summary>
    public static bool TryWallHolds(MidSheetWallRecord wall, ReadOnlySpan<Coordinate3> points, double slack, out bool holds)
    {
        holds = false;
        if (points.Length > MidSheetGeometry3d.MaximumPoints)
            return false;
        var shape = wall switch
        {
            MidSheetWallRecord.Flat flat => (MidSheetWall)new MidSheetWall.Flat(ReadPlane(flat.Face), flat.Thickness),
            MidSheetWallRecord.Drafted draft => new MidSheetWall.Drafted(ReadPlane(draft.First), ReadPlane(draft.Second)),
            MidSheetWallRecord.Round round => new MidSheetWall.Round(new(Read(round.AxisPoint), ReadVector(round.AxisDirection)),
                round.InnerRadius, round.OuterRadius),
            _ => null,
        };
        if (shape is null)
            return false;
        return MidSheetGeometry3d.TryWallHolds(shape, ReadPoints(points), slack, out holds);
    }

    /// <summary>Measures the unsigned projected area of an ordered polygon.</summary>
    public static bool TryGetPolygonArea(ReadOnlySpan<Coordinate3> corners, out double area)
    {
        area = default;
        return corners.Length <= MidSheetGeometry3d.MaximumPoints && MidSheetGeometry3d.TryGetPolygonArea(ReadPoints(corners), out area);
    }

    /// <summary>Projects a portable point along the plane's normal.</summary>
    public static bool TryProjectToPlane(OutwardPlaneRecord plane, Coordinate3 point, out Coordinate3 projected)
    {
        var valid = MidSheetGeometry3d.TryProjectToPlane(ReadPlane(plane), Read(point), out var result);
        projected = Write(result);
        return valid;
    }

    /// <summary>Reads portable coordinates along the two axes of a frame.</summary>
    public static bool TryReadInFrame(FrameRecord frame, Coordinate3 point, out Coordinate2 uv)
    {
        var valid = MidSheetGeometry3d.TryReadInFrame(Read(frame.Origin), ReadVector(frame.XAxis), ReadVector(frame.YAxis),
            Read(point), out var result);
        uv = new(result.X, result.Y);
        return valid;
    }

    /// <summary>Maps a planar coordinate along the two axes of a frame.</summary>
    public static bool TryReadFromFrame(FrameRecord frame, Coordinate2 uv, out Coordinate3 point)
    {
        var valid = MidSheetGeometry3d.TryReadFromFrame(Read(frame.Origin), ReadVector(frame.XAxis), ReadVector(frame.YAxis),
            new(uv.X, uv.Y), out var result);
        point = Write(result);
        return valid;
    }

    /// <summary>Intersects the original material with eight translated copies to remove narrow sections.</summary>
    /// <param name="regions">The exact outer and inner boundaries of each planar material region.</param>
    /// <param name="width">The finite positive width used to translate each copy by half that distance.</param>
    /// <param name="tolerance">The tolerance of the planar Boolean operations.</param>
    /// <param name="cancellationToken">Cancels the Boolean evaluations.</param>
    /// <returns>The common material, including holes. An empty input gives an empty result.</returns>
    /// <remarks>The eight directions leave some area of a narrow curved or branched part when it survives their common intersection.</remarks>
    public static ImmutableArray<PlanarProfileRegionRecord> Erode(ReadOnlySpan<PlanarProfileRegionRecord> regions, double width,
        double tolerance, CancellationToken cancellationToken = default)
    {
        if (regions.IsEmpty)
            return [];
        var source = new PlanarProfileRegion[regions.Length];
        for (var i = 0; i < source.Length; i++)
            source[i] = PlanarProfileConverter.ToKernel(regions[i]);
        var copies = MidSheetGeometry3d.CreateErodingCopies(source, width);
        var common = copies[0];
        foreach (var copy in copies.AsSpan()[1..])
        {
            cancellationToken.ThrowIfCancellationRequested();
            common = PlanarProfileBoolean.Combine(common.AsSpan(), copy.AsSpan(), PlanarBooleanOperation.Intersection, tolerance,
                cancellationToken);
            if (common.IsEmpty)
                return [];
        }
        return [.. common.Select(PlanarProfileConverter.ToRecord)];
    }

    internal static Plane3d ReadPlane(OutwardPlaneRecord value) => new(Read(value.Point), ReadVector(value.Normal));

    internal static Point3d[] ReadPoints(ReadOnlySpan<Coordinate3> points)
    {
        var result = new Point3d[points.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = Read(points[i]);
        return result;
    }
}
