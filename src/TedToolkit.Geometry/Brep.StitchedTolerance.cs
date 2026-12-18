// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cover_widest_tolerance and set_tolerance in solidcore-kernel/src/topology/brep/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep CoverWidestStitchTolerance()
    {
        var widest = 0d;
        foreach (var face in _faces)
            widest = Math.Max(widest, face.Tolerance);
        foreach (var edge in _edges)
            widest = Math.Max(widest, edge.Tolerance);
        foreach (var vertex in _vertices)
            widest = Math.Max(widest, vertex.Tolerance);

        // Managed snapshots can explicitly represent exact geometry at zero body
        // and entity tolerances. That case needs no size-based tolerance estimate.
        if (widest == 0 || !double.IsFinite(widest) || widest < WideVertexToleranceRatio * Tolerance)
            return this;
        var floor = widest * 1.01 / WideVertexToleranceRatio;
        if (!double.IsFinite(floor))
            floor = widest / WideVertexToleranceRatio * 1.01;
        if (floor <= Tolerance)
            return this;

        var faces = Array.ConvertAll(_faces, face => face.Tolerance < floor ? face.WithTolerance(floor) : face);
        var edges = Array.ConvertAll(_edges, edge => edge.Tolerance < floor ? edge with { Tolerance = floor } : edge);
        var vertices = Array.ConvertAll(_vertices, vertex => vertex.Tolerance < floor ? vertex with { Tolerance = floor } : vertex);
        return new(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: floor)
        {
            SweepRecordFaceOrder = SweepRecordFaceOrder,
            SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
            NativeSweepRadialStarts = NativeSweepRadialStarts,
        };
    }
}
