// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/cap.rs::{three_planes_point,line_planes_points}.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds the unique point where three planes given by portable unit normals and signed heights meet.</summary>
    /// <inheritdoc cref="Plane3d.IntersectThreePlanes" path="/param|/returns"/>
    public static Coordinate3? IntersectThreePlanes((Coordinate3 Normal, double Height) first,
        (Coordinate3 Normal, double Height) second, (Coordinate3 Normal, double Height) third) =>
        Plane3d.IntersectThreePlanes((ReadVector(first.Normal), first.Height),
            (ReadVector(second.Normal), second.Height), (ReadVector(third.Normal), third.Height)) is { } point
            ? Write(point) : null;

    /// <summary>Finds the finite intersections of an infinite line with planes given by portable unit normals and signed heights.</summary>
    /// <inheritdoc cref="Plane3d.IntersectLineWithPlanes" path="/param|/returns"/>
    public static (double Distance, Coordinate3 Point)[] IntersectLineWithPlanes(Coordinate3 from, Coordinate3 to,
        ReadOnlySpan<(Coordinate3 Normal, double Height)> planes, double close)
    {
        var kernelPlanes = new (Vector3d Normal, double Height)[planes.Length];
        for (var i = 0; i < planes.Length; i++)
            kernelPlanes[i] = (ReadVector(planes[i].Normal), planes[i].Height);
        return Array.ConvertAll(Plane3d.IntersectLineWithPlanes(Read(from), Read(to), kernelPlanes, close),
            hit => (hit.Distance, Write(hit.Point)));
    }
}
