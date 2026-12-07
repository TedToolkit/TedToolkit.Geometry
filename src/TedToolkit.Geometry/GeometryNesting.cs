// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts check_geometry_nesting in SolidCore's surface/surface/p2.rs.

namespace TedToolkit.Geometry;

internal static class GeometryNesting
{
    internal const int MaximumDepth = 32;

    // Store the longest path when a wrapper is constructed. A shared child counts at
    // each of its containing paths without visiting its descendants again.
    internal static int Include(object child, string parameterName)
    {
        var depth = (child switch
        {
            OffsetSurface3d surface => surface.GeometryDepth,
            CurveBoundedSurface3d surface => surface.GeometryDepth,
            SurfaceInVolume3d surface => surface.GeometryDepth,
            LinearExtrusionSurface3d surface => surface.GeometryDepth,
            PlacedRevolutionSurface3d surface => surface.GeometryDepth,
            ProceduralBlendSurface3d surface => surface.Definition.GeometryDepth,
            ProceduralBlendDefinition3d surface => surface.GeometryDepth,
            ProjectedCurve3d curve => curve.GeometryDepth,
            OffsetCurve3d curve => curve.GeometryDepth,
            CurveInVolume3d curve => curve.GeometryDepth,
            CompositeCurve3d curve => curve.GeometryDepth,
            SurfaceIntersectionCurve3d curve => curve.GeometryDepth,
            BoundedUvCurve curve => curve.GeometryDepth,
            SurfaceIsoCurve3d or CurveOnSurface => 1,
            VolumeMap3d volume => volume.MapCount - 1,
            _ => 0,
        }) + 1;
        if (depth > MaximumDepth)
            throw new ArgumentException("The geometry exceeds the supported nesting depth of 32.", parameterName);
        return depth;
    }
}
