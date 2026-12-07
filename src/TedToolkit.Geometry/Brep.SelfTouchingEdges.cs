// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the copy-pair selection in solidcore/src/boolean/api_brep.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Two coincident edge copies along which a boundary representation touches itself.</summary>
/// <param name="Survivor">The first edge in the group, in the same body.</param>
/// <param name="Copy">An edge with distinct incident faces and the same vertex pair.</param>
/// <param name="SameDirection">Whether the increasing directions start at the same vertex.</param>
public readonly record struct BrepTouchingEdgePair(BrepEdgeId Survivor, BrepEdgeId Copy, bool SameDirection);

public sealed partial class Brep
{
    /// <summary>Glues compatible copies of self-touching edges in one topology edit.</summary>
    /// <param name="body">The edited snapshot on success, or this body if the edit cannot be completed.</param>
    /// <param name="joinedCount">The number of duplicate edges removed.</param>
    /// <param name="cancellationToken">Cancels edge selection and topology validation.</param>
    /// <returns>True if all selected pairs could be joined with compatible trim parameters and attributes.</returns>
    /// <remarks>
    /// The two edge ranges of each pair must have a certified correspondence at equal fractions in their
    /// topological direction. Edge IDs may change when the duplicate copies are removed.
    /// </remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGlueSelfTouchingEdges(out Brep body, out int joinedCount, CancellationToken cancellationToken = default)
    {
        body = this;
        joinedCount = 0;
        var pairs = FindSelfTouchingEdgePairs(cancellationToken);
        if (pairs.Length == 0 || BrepStitcher.GlueSelfTouchingEdges(this, pairs, cancellationToken) is not { } edited)
            return false;
        body = edited;
        joinedCount = pairs.Length;
        return true;
    }

    /// <summary>Finds duplicate edges with disjoint incident faces and a certified whole-edge coincidence.</summary>
    /// <param name="cancellationToken">Cancels the topology and curve queries.</param>
    /// <returns>Edge pairs in which the first compatible edge retains every compatible copy.</returns>
    /// <remarks>
    /// The query compares edges of the same curve family sharing two distinct vertex IDs. It uses the body
    /// tolerance and excludes wires and edges that occur more than once on one face. It leaves the body intact.
    /// </remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepTouchingEdgePair[] FindSelfTouchingEdgePairs(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var byVertices = new SortedDictionary<(int A, int B), List<BrepEdgeId>>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                ReadTouchingCurveFamily(edge.Curve) == TouchingCurveFamily.Unsupported)
                continue;
            var ends = (Math.Min(start.Index, end.Index), Math.Max(start.Index, end.Index));
            if (!byVertices.TryGetValue(ends, out var bucket))
                byVertices.Add(ends, bucket = []);
            bucket.Add(new(i));
        }

        var candidateBuckets = byVertices.Values.Where(bucket => bucket.Count > 1).ToArray();
        if (candidateBuckets.Length == 0)
            return [];
        var shelledFaces = new HashSet<BrepFaceId>();
        foreach (var shell in _shells)
            foreach (var use in shell.Faces)
                shelledFaces.Add(use.Face);

        var result = new List<BrepTouchingEdgePair>();
        foreach (var bucket in candidateBuckets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var available = new List<TouchingEdge>(bucket.Count);
            foreach (var id in bucket)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var faces = ReadTouchingFaces(id, shelledFaces);
                if (faces is not null)
                    available.Add(new(id, ReadTouchingCurveFamily(GetEdge(id).Curve), faces));
            }

            var assigned = new HashSet<BrepEdgeId>();
            for (var i = 0; i < available.Count; i++)
            {
                var survivor = available[i];
                if (assigned.Contains(survivor.Id))
                    continue;
                var first = GetEdge(survivor.Id);
                for (var j = i + 1; j < available.Count; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var copy = available[j];
                    if (copy.Family != survivor.Family || assigned.Contains(copy.Id) || survivor.Faces.Overlaps(copy.Faces))
                        continue;
                    var second = GetEdge(copy.Id);
                    if (!CurveProximity.TryGetCoincidenceBound(first.Curve, first.Interval, second.Curve, second.Interval, out var bound) ||
                        !(bound <= Tolerance))
                        continue;
                    result.Add(new(survivor.Id, copy.Id, first.StartVertex == second.StartVertex));
                    survivor.Faces.UnionWith(copy.Faces);
                    assigned.Add(copy.Id);
                }
            }
        }
        return [.. result];
    }

    private HashSet<BrepFaceId>? ReadTouchingFaces(BrepEdgeId edge, HashSet<BrepFaceId> shelledFaces)
    {
        var faces = new HashSet<BrepFaceId>();
        foreach (var use in GetRadialEdgeUses(edge))
            if (!faces.Add(use.Face))
                return null;
        return faces.Overlaps(shelledFaces) ? faces : null;
    }

    private static TouchingCurveFamily ReadTouchingCurveFamily(ICurve3d curve) => curve switch
    {
        Line3d or LineSegment3d => TouchingCurveFamily.Line,
        BSplineCurve => TouchingCurveFamily.Spline,
        Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d => TouchingCurveFamily.Conic,
        _ => TouchingCurveFamily.Unsupported,
    };

    private readonly record struct TouchingEdge(BrepEdgeId Id, TouchingCurveFamily Family, HashSet<BrepFaceId> Faces);

    private enum TouchingCurveFamily { Unsupported, Line, Spline, Conic }
}
