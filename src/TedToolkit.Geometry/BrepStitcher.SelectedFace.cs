// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the face selection and merge stages of SmMerge::MergeAddedFace in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    /// <summary>Imprints a selected face against the rest of a B-rep and sews their coincident boundaries.</summary>
    /// <param name="source">The snapshot containing the selected face and the receiving topology.</param>
    /// <param name="face">The selected face ID in the input snapshot.</param>
    /// <param name="tolerance">The positive finite model-space approximation tolerance used for sewing.</param>
    /// <returns>The new topology and the measured gaps and edge joins. An isolated selection can return the input.</returns>
    /// <remarks>Intersection imprints currently support straight-edged faces with affine planar charts.
    /// Transverse cuts can subdivide both faces, and duplicate coplanar cells are merged.
    /// Existing curved rims can be sewn when they are the only contact between the face supports.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A candidate requires curved or non-affine face intersection.</exception>
    public static BrepStitchResult StitchFace(Brep source, BrepFaceId face, double tolerance = 5e-6)
    {
        ArgumentNullException.ThrowIfNull(source);
        if ((uint)face.Index >= source.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (!(tolerance > 0 && double.IsFinite(8 * tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var (imprinted, selected, duplicateFaces) = ImprintSelectedFace(source, face);
        var options = new BrepAdvancedStitchOptions(ManifoldOnly: false);
        var sewn = new StitchState(imprinted, solid: false, wellFormed: false, advanced: options,
            fastEdgeCompare: true, selectedFaces: selected).RunSelected(tolerance);
        var body = sewn.Body;
        if (duplicateFaces.Count > 0)
        {
            var keep = Enumerable.Range(0, body.Faces.Length).Select(i => !duplicateFaces.Contains(new(i))).ToArray();
            var (shells, regions) = OpenRegionsAtRemovedFaces(body, keep);
            body = KeepFaces(new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(),
                body.Faces.ToArray(), shells, regions), keep);
        }
        return new(body, body.IsManifoldSolid, sewn.StitchedEdgeCount, sewn.MaximumVertexGap, sewn.MaximumEdgeGap);
    }

    /// <summary>Assembles face snapshots in input order before imprinting and sewing a selected face.</summary>
    /// <param name="sources">The snapshots to assemble.</param>
    /// <param name="face">The selected face index in the concatenated snapshots.</param>
    /// <param name="tolerance">The positive finite approximation tolerance in model units.</param>
    /// <returns>The new topology and the measured gaps and edge joins.</returns>
    public static BrepStitchResult StitchFace(ReadOnlySpan<Brep> sources, BrepFaceId face, double tolerance = 5e-6) =>
        StitchFace(Compose(sources), face, tolerance);
}
