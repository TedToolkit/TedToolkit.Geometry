// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset and local history roles in solidcore-ops/src/history.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable result body and its exact face and edge history in record order.</summary>
public sealed record BrepHistoryResult(BrepRecord Body, BrepHistory History);

/// <summary>A sewn result and the exact lineage of its faces and edges in result order.</summary>
public sealed record BrepSewHistoryResult(BrepSewResult Sewn, BrepHistory History);

public static partial class BrepOperations
{
    /// <summary>Offsets selected faces and reports their source faces and edges after sewing.</summary>
    /// <inheritdoc cref="OffsetSurfaces(BrepRecord, ReadOnlySpan{BrepFaceId}, double, double)" path="/param"/>
    /// <returns>The sewn offset and its history relative to the input record.</returns>
    /// <remarks>Zero distance records retained copies. New edges at an opened pole and new vertex caps have no source edge or face.</remarks>
    public static BrepSewHistoryResult OffsetSurfacesWithHistory(BrepRecord record, ReadOnlySpan<BrepFaceId> faces,
        double distance, double tolerance)
    {
        var (body, closed, sourceFaces, sourceEdges) = BrepConverter.ToKernel(record).OffsetSurfacesWithLineage(faces, distance, tolerance);
        ImmutableArray<BrepFaceHistory> history = [..sourceFaces.Select(i => i < 0 ? new BrepFaceHistory([], BrepHistoryChange.Generated)
            : distance == 0 ? new([BrepHistoryFaceOrigin.Face(0, i)], BrepHistoryChange.Kept)
            : new([BrepHistoryFaceOrigin.Offset(0, i)], BrepHistoryChange.Generated))];
        return BuildSewnHistory(body, closed, history, sourceEdges);
    }

    /// <summary>Sews boundaries and reports the original edges contributing to each resulting edge.</summary>
    /// <inheritdoc cref="Stitch(BrepRecord, double)" path="/param"/>
    /// <returns>The sewn body and its history relative to the input record.</returns>
    /// <remarks>Split pieces retain their original edge. A sewn edge carries the distinct origins of its two sides.</remarks>
    public static BrepSewHistoryResult StitchWithHistory(BrepRecord record, double tolerance)
    {
        var (body, closed, sourceFaces, sourceEdges) = BrepStitcher.StitchWithLineage(BrepConverter.ToKernel(record), tolerance);
        ImmutableArray<BrepFaceHistory> history = [..sourceFaces.Select(i => new BrepFaceHistory(
            [BrepHistoryFaceOrigin.Face(0, i)], BrepHistoryChange.Kept))];
        return BuildSewnHistory(body, closed, history, sourceEdges);
    }

    /// <summary>Thickens a sheet and reports the retained skin, offset skin, wall and edge origins.</summary>
    /// <inheritdoc cref="ThickenSheet(BrepRecord, double, bool, double?, CancellationToken)" path="/param"/>
    /// <returns>The solid and its history relative to the single input sheet.</returns>
    /// <remarks>Both skins of a symmetric thickening are offsets. A wall with multiple contributing boundary edges
    /// has no single edge origin. A rail joined during cleanup retains the origins of each of its segments.</remarks>
    /// <exception cref="NotSupportedException">An offset or topology cleanup cannot report exact correspondence.</exception>
    public static BrepHistoryResult ThickenSheetWithHistory(BrepRecord sheet, double thickness, bool symmetric = false,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(sheet);
        var (body, capAndWallSources, rawEdgeSources) = source.ThickenSheetWithLineage(thickness, symmetric, tolerance, cancellationToken);
        var faceCount = sheet.Faces.Length;
        var edgeCount = sheet.Edges.Length;
        var edges = Array.ConvertAll(rawEdgeSources, origins => origins.Where(i => i < 2 * edgeCount)
            .Select(i => i % edgeCount).Distinct().Order().ToArray());
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var faceHistory = ImmutableArray.CreateBuilder<BrepFaceHistory>(record.Faces.Length);
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var role = capAndWallSources[i];
            var skinFace = role.FirstOrDefault(index => index < 2 * faceCount, -1);
            if (skinFace >= 0)
            {
                var index = skinFace % faceCount;
                faceHistory.Add(symmetric || skinFace >= faceCount
                    ? new([BrepHistoryFaceOrigin.Offset(0, index)], BrepHistoryChange.Generated)
                    : new([BrepHistoryFaceOrigin.Face(0, index)], BrepHistoryChange.Kept));
            }
            else
            {
                var sources = record.Faces[i].Loops.SelectMany(index => record.Loops[index].Trims)
                    .Where(trim => trim.Edge.HasValue).SelectMany(trim => edges[trim.Edge!.Value]).Distinct().Take(2).ToArray();
                faceHistory.Add(new(sources is [var edge] ? [BrepHistoryFaceOrigin.Edge(0, edge)] : [], BrepHistoryChange.Generated));
            }
        }
        return new(record, BuildSingleOperandHistory(record, faceHistory.MoveToImmutable(), edges));
    }

    /// <summary>Moves faces and reports their original supports and boundary edges.</summary>
    /// <inheritdoc cref="OffsetFaces(BrepRecord, ReadOnlySpan{BrepFaceId}, double, double?, CancellationToken)" path="/param"/>
    /// <returns>The displaced solid and its history relative to the input body.</returns>
    /// <remarks>Supports convex planar cells, planar strip moves, bounded curved partitions in a planar face,
    /// capped circular cylinders and frusta, closed one-face spheres, rounded spherical flats, supported followed
    /// planar and circular rounds, and moves of rectangular crowns with four equal mitred rounds.
    /// On a rounded spherical flat, the selected disk is modified and each toroidal half and boundary edge
    /// reports its corresponding source.
    /// Crown history marks the selected face modified. When an inward move consumes the straight walls,
    /// each surviving face and each translated or clipped edge reports its source in the input record.
    /// A lower edge newly formed by the intersection of a translated round and the base has an empty origin list.
    /// A new step rail has a source only when it continues an original edge.</remarks>
    /// <exception cref="NotSupportedException">The move uses a route whose topology lineage has no managed representation.</exception>
    public static BrepHistoryResult OffsetFacesWithHistory(BrepRecord body, ReadOnlySpan<BrepFaceId> faces, double distance,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(body);
        var (moved, faceSources, edgeSources) = source.OffsetFacesWithLineage(faces, distance, tolerance, cancellationToken);
        var record = BrepConverter.ToRecordWithRadialUses(moved);
        var selected = faces.ToArray().ToHashSet();
        var descendants = faceSources.SelectMany(origins => origins).ToLookup(i => i);
        ImmutableArray<BrepFaceHistory> history = [..faceSources.Select(origins => new BrepFaceHistory(
            [..origins.Select(i => BrepHistoryFaceOrigin.Face(0, i))], origins.Length switch
            {
                0 => BrepHistoryChange.Generated,
                > 1 => BrepHistoryChange.Merged,
                _ when descendants[origins[0]].Count() > 1 => BrepHistoryChange.Split,
                _ => selected.Contains(new(origins[0])) ? BrepHistoryChange.Modified : BrepHistoryChange.Kept,
            }))];
        return new(record, BuildSingleOperandHistory(record, history, edgeSources));
    }

    private static BrepHistory BuildSingleOperandHistory(BrepRecord record, ImmutableArray<BrepFaceHistory> faceHistory, int[][] edges) =>
        new(1, faceHistory, [..record.Edges.Select((edge, i) => new BrepEdgeHistory(
            [..edge.Uses!.Value.Select(use => use.Face).Distinct().Order()],
            [..edges[i].Select(source => new BrepHistoryEdgeOrigin.Edge(0, source))]))]);

    private static BrepSewHistoryResult BuildSewnHistory(Brep body, bool closed, ImmutableArray<BrepFaceHistory> faces, int[][] edges)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        return new(new(record, closed, ReadOpenEdges(body)), BuildSingleOperandHistory(record, faces, edges));
    }
}
