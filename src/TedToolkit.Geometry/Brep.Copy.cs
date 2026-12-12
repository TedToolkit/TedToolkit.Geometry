// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the snapshot semantics of SmApiBrepCopy in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Copies the complete topology of this B-rep into an independent snapshot.</summary>
    /// <returns>A new snapshot with equivalent geometry, entity IDs, and attributes.</returns>
    /// <remarks>The two snapshots share immutable support geometry. The copy preserves curve types,
    /// surface parameterizations, and the orientations and incidence of topology.</remarks>
    public Brep Copy()
    {
        var loops = Array.ConvertAll(_loops, loop => loop.Copy());
        var faces = Array.ConvertAll(_faces, face => face.WithLoops(face.Loops.ToArray()));
        var shells = Array.ConvertAll(_shells, shell =>
            new BrepShell(shell.Region, shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length));
        var regions = Array.ConvertAll(_regions, region => new BrepRegion(region.IsExterior, region.Shells.ToArray(), region.IsVoid));
        return new((BrepVertex[])_vertices.Clone(), (BrepEdge[])_edges.Clone(), loops, faces, shells, regions, _authoredRadialUses,
            tolerance: Tolerance)
        {
            SweepRecordFaceOrder = SweepRecordFaceOrder,
            SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
            NativeSweepRadialStarts = NativeSweepRadialStarts,
        };
    }
}
