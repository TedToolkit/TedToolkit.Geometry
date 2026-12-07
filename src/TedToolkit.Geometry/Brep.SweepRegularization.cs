// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the cleanup sequence in sweep/topology_sweep/regularize.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Regularizes the result of a translational sweep.</summary>
    /// <param name="sweptFaces">The faces created by the sweep, identified in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the boundary tests and topology edits.</param>
    /// <returns>The regularized body, or this snapshot when every face and loop is retained.</returns>
    /// <remarks>Selected faces with degenerate boundary at one quarter of the body tolerance are squeezed using
    /// the body tolerance. The result then receives the isolated inner slit cleanup.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep RegularizeTranslatedSweep(ReadOnlySpan<BrepFaceId> sweptFaces, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var selected = new SortedSet<int>();
        foreach (var face in sweptFaces)
        {
            if ((uint)face.Index >= (uint)_faces.Length)
                throw new ArgumentOutOfRangeException(nameof(sweptFaces), "A face ID is outside this snapshot.");
            selected.Add(face.Index);
        }

        var body = this;
        var removed = 0;
        foreach (var original in selected)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(original - removed);
            if (!body.IsFaceBoundaryDegenerate(face, Tolerance / 4, checkInterior: false, cancellationToken))
                continue;
            body = body.SqueezeFace(face, Tolerance, cancellationToken).Body;
            removed++;
        }
        return body.RemoveIsolatedInnerSlits(cancellationToken);
    }
}
