// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts positive-weight hulls in offset/offset_executive/consumed.rs and clip.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Vector3d[]? ReadRibEdgeHull(BrepEdge edge, Point3d origin)
    {
        try
        {
            var curve = ExactBoundarySpline(edge);
            return curve is null ? null : ReadRibHull(curve.ControlPoints, curve.Weights, origin);
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return null;
        }
    }

    private static Vector3d[]? ReadRibHull(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, Point3d origin)
    {
        if (points.IsEmpty)
            return null;
        foreach (var weight in weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return null;
        var local = new Vector3d[points.Length];
        for (var i = 0; i < local.Length; i++)
        {
            local[i] = points[i].OffsetFrom(origin);
            if (!local[i].IsFinite)
                return null;
        }
        return local;
    }
}
