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
    /// <summary>Contracts certified degenerate open edges and deletes supported degenerate closed edges.</summary>
    /// <param name="cancellationToken">Cancels the scan or construction of an edited body.</param>
    /// <returns>An edited snapshot and decisions referring to the input IDs.</returns>
    /// <remarks>The pass rechecks the initial candidates in reverse order. An open contraction moves the higher-tolerance
    /// vertex to the endpoint midpoint, then re-ends its neighboring curves and trims. The start survives a tolerance tie.
    /// An uncertified contraction leaves its edge in place. A terminal topology refusal ends the pass.</remarks>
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
            if (!body.TryReadCertifiedHealingDegenerateEdge(edge, cancellationToken, out var point, out var bound))
                continue;

            var start = edge.StartVertex!.Value;
            var end = edge.EndVertex!.Value;
            if (start != end)
            {
                if (body.TryCollapseShortEdge(id, point, out var contracted, out var collapse, out var refusal, cancellationToken, bound))
                {
                    edits.Add(new(id, sourceVertices[collapse!.Survivor.Index], sourceVertices[collapse.Removed.Index]));
                    sourceVertices.RemoveAt(collapse.Removed.Index);
                    body = contracted;
                    continue;
                }
                if (refusal.Kind != BrepShortEdgeRefusalKind.Topology)
                    continue;
                refused.Add(id);
                break;
            }

            if (body.GetRadialEdgeUses(id).Length > 1)
            {
                refused.Add(id);
                break;
            }
            var candidate = body.BuildLocalHealingTopology(id, start, null, body.GetVertex(start), body._edges, null, cancellationToken);
            if (candidate is null || candidate.CheckTopology(cancellationToken).Length != 0)
            {
                refused.Add(id);
                break;
            }
            edits.Add(new(id, sourceVertices[start.Index], null));
            body = candidate;
        }
        return new(body, edits.ToImmutable(), refused.ToImmutable());
    }
}
