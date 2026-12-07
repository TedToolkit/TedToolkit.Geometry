// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts affine frame and placement helpers in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Constructs a right-handed placement using the normal and projected reference direction.</summary>
    /// <param name="origin">The source origin.</param>
    /// <param name="normal">The desired local Z direction. A missing or degenerate normal uses global Z.</param>
    /// <param name="reference">The desired local X direction, with a usable global basis as fallback.</param>
    public static FacetPlacementRecord CreateRigidPlacement(Coordinate3 origin, Coordinate3? normal = null,
        Coordinate3? reference = null)
    {
        var z = normal is { } n ? FacetCircularSampling.Unit(Vector(n), 1e-9) ?? new(0, 0, 1) : new Vector3d(0, 0, 1);
        var x = FacetCircularSampling.Perpendicular(z, reference is { } xDirection ? Vector(xDirection) : null, 1e-9);
        return new(origin, Write(x.AsPoint()), Write(z.AsPoint()));
    }

    /// <summary>Builds the affine axis images for an interchange map.</summary>
    /// <param name="origin">The mapped origin.</param>
    /// <param name="scales">The signed scale for each of the three axes.</param>
    /// <param name="xAxis">The direction of the mapped X axis, or global X.</param>
    /// <param name="yAxis">The direction of the mapped Y axis, or Z cross X.</param>
    /// <param name="zAxis">The direction of the mapped Z axis, or global Z.</param>
    public static FacetAxisMapRecord CreateAxisMap(Coordinate3 origin, Coordinate3 scales, Coordinate3? xAxis = null,
        Coordinate3? yAxis = null, Coordinate3? zAxis = null)
    {
        var x = xAxis is { } xValue ? Normalize(Vector(xValue)) : new Vector3d(1, 0, 0);
        var z = zAxis is { } zValue ? Normalize(Vector(zValue)) : new Vector3d(0, 0, 1);
        var y = yAxis is { } yValue ? Normalize(Vector(yValue)) : z.Cross(x);
        return new(origin, Write(x.Scale(scales.X).AsPoint()), Write(y.Scale(scales.Y).AsPoint()), Write(z.Scale(scales.Z).AsPoint()));

        static Vector3d Normalize(Vector3d v) => FacetCircularSampling.Unit(v) ?? v;
    }

    /// <summary>Maps a source point through the inner placement, affine map and outer placement.</summary>
    public static Coordinate3 TransformPoint(FacetMappedFrameRecord frame, Coordinate3 point) =>
        Write(ReadFrame(frame).Transform(new Point3d(point.X, point.Y, point.Z)));

    /// <summary>Folds the source frame into one placement when its affine map is rigid and right-handed.</summary>
    public static bool TryFoldPlacement(FacetMappedFrameRecord frame, out FacetPlacementRecord placement)
    {
        var folded = ReadFrame(frame).FoldRigidPlacement();
        placement = folded is { } transform ? WritePlacement(transform) : default;
        return folded.HasValue;
    }

    /// <summary>Maps a sweep while retaining independent axis scales and reflections.</summary>
    /// <param name="frame">The enclosing placements and affine map.</param>
    /// <param name="position">The sweep's original placement.</param>
    /// <param name="direction">The sweep's direction in its original placement coordinates.</param>
    /// <param name="depth">The original distance along the sweep direction.</param>
    /// <param name="image">The right-handed output placement and scaled sweep on success.</param>
    /// <returns>True when the mapped sweep axes keep usable lengths and remain perpendicular.</returns>
    public static bool TryMapSweep(FacetMappedFrameRecord frame, FacetPlacementRecord position, Coordinate3 direction, double depth,
        [NotNullWhen(true)] out FacetMappedSweepRecord? image)
    {
        var mapped = ReadFrame(frame).MapSweep(ReadPlacement(position), Vector(direction), depth);
        image = mapped is { } sweep ? new(WritePlacement(sweep.Placement), Write(sweep.Direction.AsPoint()),
            sweep.Depth, sweep.ScaleX, sweep.ScaleY) : null;
        return image is not null;
    }

    private static FacetMappedFrame ReadFrame(FacetMappedFrameRecord frame)
    {
        var outer = ReadPlacement(frame.Outer ?? FacetPlacementRecord.Identity);
        var inner = ReadPlacement(frame.Inner ?? FacetPlacementRecord.Identity);
        var map = frame.Map is { } raw
            ? new Transform3d(new Point3d(raw.Origin.X, raw.Origin.Y, raw.Origin.Z), Vector(raw.XAxis), Vector(raw.YAxis), Vector(raw.ZAxis))
            : Transform3d.Identity;
        return new(outer, map, inner);
    }

    private static FacetPlacementRecord WritePlacement(Transform3d transform) =>
        new(Write(transform.Origin), Write(transform.XAxis.AsPoint()), Write(transform.ZAxis.AsPoint()));
}
