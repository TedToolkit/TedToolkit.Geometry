// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p3.rs::fix_degen_edges.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An edge removed by the degenerate-edge healing pass.</summary>
/// <param name="Edge">The deleted edge in the input snapshot.</param>
/// <param name="Survivor">The retained original vertex in the topology at the time of the edit.</param>
/// <param name="Removed">The deleted original vertex, or null for a closed edge.</param>
public readonly record struct BrepDegenerateEdgeEdit(BrepEdgeId Edge, BrepVertexId Survivor, BrepVertexId? Removed);

/// <summary>The body and decisions from repairing the initially detected degenerate edges.</summary>
/// <param name="Body">The resulting immutable body.</param>
/// <param name="Edits">Completed changes in reverse candidate order.</param>
/// <param name="RefusedEdges">Candidates the pass could not represent in the resulting topology.</param>
public sealed record BrepDegenerateEdgeRepair(Brep Body, ImmutableArray<BrepDegenerateEdgeEdit> Edits,
    ImmutableArray<BrepEdgeId> RefusedEdges);

public sealed partial class Brep
{
    /// <summary>Squeezes edges flagged as geometrically degenerate onto their start vertex and deletes supported closed edges.</summary>
    /// <param name="cancellationToken">Cancels the scan or construction of an edited body.</param>
    /// <returns>An edited snapshot and decisions referring to the input IDs.</returns>
    /// <remarks>The pass walks the initial candidates in reverse order and keeps neighboring spatial curves and trims.
    /// It deletes closed wire edges and closed lamina edges with one occurrence. The pass stops at the first refused edit.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepDegenerateEdgeRepair RepairDegenerateEdges(CancellationToken cancellationToken = default)
    {
        var analysis = AnalyzeHealing(cancellationToken);
        var body = this;
        var edits = ImmutableArray.CreateBuilder<BrepDegenerateEdgeEdit>();
        var refused = ImmutableArray.CreateBuilder<BrepEdgeId>();
        var sourceVertices = Enumerable.Range(0, _vertices.Length).Select(index => new BrepVertexId(index)).ToList();
        for (var i = analysis.Edges.Length - 1; i >= 0; i--)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((analysis.Edges[i].Findings & BrepHealingFindings.DegenerateEdge) == 0)
                continue;
            var id = analysis.Edges[i].Edge;
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                (start == end && body.GetRadialEdgeUses(id).Length > 1))
            {
                refused.Add(id);
                break;
            }
            BrepVertexId? removed = start == end ? null : end;
            var candidate = body.BuildLocalHealingTopology(id, start, removed, body.GetVertex(start), body._edges, null, cancellationToken);
            if (candidate is null || candidate.CheckTopology(cancellationToken).Length != 0)
            {
                refused.Add(id);
                break;
            }
            edits.Add(new(id, sourceVertices[start.Index], removed is { } vertex ? sourceVertices[vertex.Index] : null));
            if (removed is { } drop)
                sourceVertices.RemoveAt(drop.Index);
            body = candidate;
        }
        return new(body, edits.ToImmutable(), refused.ToImmutable());
    }
}
