// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p2.rs::cache_degen_faces and p3.rs::fix_degen_faces.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The candidate faces and edits from the degenerate-face healing pass.</summary>
/// <param name="Body">The resulting immutable body.</param>
/// <param name="Candidates">Faces classified as degenerate in the input snapshot.</param>
/// <param name="RemovedFaces">Input IDs of the faces successfully removed in the pass.</param>
/// <param name="RefusedFaces">Input IDs of candidates whose edits could not be completed.</param>
public sealed record BrepDegenerateFaceRepair(Brep Body, ImmutableArray<BrepFaceId> Candidates,
    ImmutableArray<BrepFaceId> RemovedFaces, ImmutableArray<BrepFaceId> RefusedFaces);

public sealed partial class Brep
{
    /// <summary>Squeezes degenerate faces and removes their released wire edges and isolated points.</summary>
    /// <param name="cancellationToken">Cancels classification or topology edits.</param>
    /// <returns>An immutable snapshot with the candidate and removal decisions in input face IDs.</returns>
    /// <remarks>The initial classification uses each edge's zone and skips the interior UV probe.
    /// Local stitching uses twice the body tolerance. A refused candidate retains its input snapshot and the pass continues.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepDegenerateFaceRepair RepairDegenerateFaces(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var candidates = ImmutableArray.CreateBuilder<BrepFaceId>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            if (IsFaceBoundaryDegenerate(face, checkInterior: false, cancellationToken: cancellationToken))
                candidates.Add(face);
        }

        var body = this;
        var removed = ImmutableArray.CreateBuilder<BrepFaceId>();
        var refused = ImmutableArray.CreateBuilder<BrepFaceId>();
        foreach (var original in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(original.Index - removed.Count);
            try
            {
                var squeezed = body.SqueezeFaceCore(face, null, out var boundaryVertices, out var boundaryEdges, cancellationToken).Body;
                body = squeezed.PruneReleasedFaceBoundary(boundaryVertices, boundaryEdges, cancellationToken);
                removed.Add(original);
            }
            catch (Exception error) when (error is ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // Keep the last complete topology if the local stitch cannot finish.
                refused.Add(original);
            }
        }
        return new(body, candidates.ToImmutable(), removed.ToImmutable(), refused.ToImmutable());
    }

    private Brep PruneReleasedFaceBoundary(BrepVertexId[] boundaryVertices, BrepEdgeId[] boundaryEdges, CancellationToken cancellationToken)
    {
        var removablePoints = boundaryVertices.ToHashSet();
        var edgeCandidates = boundaryEdges.ToHashSet();
        var releasedWires = new HashSet<BrepEdgeId>();
        foreach (var shell in _shells)
            foreach (var edge in shell.WireEdges)
                if (edgeCandidates.Contains(edge))
                    releasedWires.Add(edge);
        if (releasedWires.Count == 0 && !_shells.Any(shell => shell.Vertex is { } point && removablePoints.Contains(point)))
            return this;

        // A split can introduce an endpoint outside the original face's vertex set.
        // Keep such a vertex as point topology if the deleted wire owned its last use.
        var possiblyIsolated = new Dictionary<BrepVertexId, BrepRegionId>();
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var edge in shell.WireEdges)
            {
                if (!releasedWires.Contains(edge))
                    continue;
                var wire = GetEdge(edge);
                RememberEndpoint(wire.StartVertex, shell.Region);
                RememberEndpoint(wire.EndVertex, shell.Region);
            }
        }
        if (possiblyIsolated.Count != 0)
        {
            foreach (var face in _faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var vertex in GetFaceBoundary(face).Vertices)
                    possiblyIsolated.Remove(vertex);
            }
            foreach (var shell in _shells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (shell.Vertex is { } point)
                    possiblyIsolated.Remove(point);
                foreach (var edge in shell.WireEdges)
                {
                    if (releasedWires.Contains(edge))
                        continue;
                    var wire = GetEdge(edge);
                    if (wire.StartVertex is { } start)
                        possiblyIsolated.Remove(start);
                    if (wire.EndVertex is { } end)
                        possiblyIsolated.Remove(end);
                }
            }
        }

        var shells = new List<BrepShell>(_shells.Length);
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (shell.Vertex is { } point && removablePoints.Contains(point))
                continue;
            var retained = shell.WireEdges.ToArray().Where(edge => !releasedWires.Contains(edge)).ToArray();
            if (retained.Length == shell.WireEdges.Length)
                shells.Add(shell);
            else
                AddConnectedShells(shell.Region, [new(shell.Region, shell.Faces.ToArray(), retained)], shells, cancellationToken);
        }
        foreach (var (vertex, region) in possiblyIsolated)
            shells.Add(new(region, [], [], vertex));

        var membership = Enumerable.Range(0, shells.Count).ToLookup(i => shells[i].Region);
        var regions = _regions.Select((region, i) => new BrepRegion(region.IsExterior,
            membership[new(i)].Select(id => new BrepShellId(id)).ToArray(), region.IsVoid)).ToArray();
        var draft = new Brep(_vertices, _edges, _loops, _faces, shells.ToArray(), regions, _authoredRadialUses, tolerance: Tolerance);
        var keep = Enumerable.Repeat(true, _faces.Length).ToArray();
        return BrepStitcher.KeepFaces(draft, keep, keepRadialOrder: true).ReanchorAuthoredRadialUses(cancellationToken);

        void RememberEndpoint(BrepVertexId? vertex, BrepRegionId region)
        {
            if (vertex is { } id && !removablePoints.Contains(id))
                possiblyIsolated.TryAdd(id, region);
        }
    }
}
