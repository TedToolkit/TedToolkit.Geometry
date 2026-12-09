// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Carries the split notifications from topology/brep/p9.rs through Boolean boundary selection.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class BrepProvenance
{
    /// <summary>Imprints boundary intersections on this snapshot and carries its application values.</summary>
    /// <param name="tool">The body supplying the intersection geometry.</param>
    /// <param name="tolerance">The optional finite positive model tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection and topology reconstruction.</param>
    /// <returns>The imprinted snapshot with values on its surviving and split entities.</returns>
    /// <exception cref="ArgumentNullException">The tool is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A section or coincident face requires an unsupported topology edit.</exception>
    public BrepProvenance Imprint(Brep tool, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var imprint = Body.ImprintSections(tool, tolerance, cancellationToken, trackProvenance: true);
        cancellationToken.ThrowIfCancellationRequested();
        return AfterImprint(imprint);
    }

    /// <summary>Combines closed manifold snapshots and carries application values along the selected boundary.</summary>
    /// <param name="first">The primary operand.</param>
    /// <param name="second">The other operand.</param>
    /// <param name="operation">The material to retain.</param>
    /// <param name="tolerance">The optional finite positive model tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection and topology reconstruction.</param>
    /// <returns>The selected material and its application values.</returns>
    /// <remarks>Transverse sections propagate edge and face split rules before material selection.
    /// A split keeps the value on the retained entity. Edge rules receive the curve split and then
    /// the topology split, with the latter receiving the value already placed on the new edge.
    /// Retained boundary mates copy values for application IDs missing on the primary entity.
    /// Coincident boundary assembly carries values through cleanup with exact entity origins.
    /// Joining opposed planar boundaries carries values through the supported edge and vertex
    /// cleanup. A merge of attributed planar faces requires the original radial ordering.
    /// At a supported tangent cylinder and panel contact, the cylinder supplies the shared seam and its endpoints.
    /// The imprinted panel and split boundary edges carry their own values through the split rules.</remarks>
    /// <exception cref="ArgumentNullException">An operand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The operation or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">An edit cannot identify its application value transfers.</exception>
    public static BrepProvenance Boolean(BrepProvenance first, BrepProvenance second, BrepBooleanOperation operation,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        var trace = first.HasValues || second.HasValues ? new BrepBooleanTrace() : null;
        var body = trace is null ? Brep.Boolean(first.Body, second.Body, operation, tolerance, cancellationToken)
            : Brep.BooleanWithProvenance(first.Body, second.Body, operation, tolerance, cancellationToken, trace);
        cancellationToken.ThrowIfCancellationRequested();
        if (trace?.RejoinedContact is { } rejoined)
            return first.AfterRejoinedContact(body, rejoined);
        if (ReferenceEquals(body, first.Body))
            return first;
        if (ReferenceEquals(body, second.Body))
            return second;
        if (trace is null || body.Faces.IsEmpty)
            return new(body);
        if (trace.RetainedOperand >= 0)
        {
            var operand = trace.RetainedOperand == 0 ? first : second;
            return new(body, operand._faces, operand._edges, operand._vertices);
        }
        if (trace.TangentUnion is { } tangent)
            return AfterTangentUnion(body, first, second, tangent, cancellationToken);
        if (trace.Boundary is not { } boundary)
            throw new NotSupportedException("This Boolean boundary cannot identify its application value transfers.");
        if (trace.PlanarCleanup is { } cleanup)
            return AfterPlanarCleanup(body, first, second, boundary, cleanup, trace.Imprints, cancellationToken);
        if (trace.PeriodicCleanup is { } periodic)
            return AfterPeriodicCleanup(body, first, second, boundary, periodic, cancellationToken);
        if (!trace.CopyMatedBoundaryValues)
        {
            if (trace.Imprints is not { } imprints)
                throw new NotSupportedException("This Boolean boundary cannot identify its application value transfers.");
            foreach (var (other, index) in boundary.JointEdges)
            {
                var operand = other ? second : first;
                var imprint = other ? imprints.Second : imprints.First;
                if (operand._edges.ContainsKey(imprint.Edits!.GetEdgeSource(index)))
                    throw new NotSupportedException("A shared attributed Boolean edge requires its original coincidence notifications.");
            }
            foreach (var (other, index) in boundary.JointVertices)
                if ((other ? second : first)._vertices.ContainsKey(index))
                    throw new NotSupportedException("A shared attributed Boolean vertex requires its original coincidence notifications.");
        }

        var a = trace.Imprints.HasValue ? first.AfterImprint(trace.Imprints.Value.First) : first;
        var b = trace.Imprints.HasValue ? second.AfterImprint(trace.Imprints.Value.Second) : second;
        var edges = SelectOperands(a._edges, b._edges, boundary.Edges);
        var vertices = SelectOperands(a._vertices, b._vertices, boundary.Vertices);
        var staged = new BrepProvenance(trace.RedundantCleanup?.Input ?? body, SelectOperands(a._faces, b._faces, boundary.Faces),
            CopyMissingValues(edges, b._edges, boundary.EdgeCopies), CopyMissingValues(vertices, b._vertices, boundary.VertexCopies));
        return trace.RedundantCleanup is { } redundant ? staged.AfterRedundantCleanup(body, redundant.Stages, cancellationToken) : staged;
    }

    private bool HasValues => !_faces.IsEmpty || !_edges.IsEmpty || !_vertices.IsEmpty;

    private static BrepProvenance AfterPlanarCleanup(Brep body, BrepProvenance first, BrepProvenance second,
        BrepBooleanBoundaryOrigins boundary, BrepBooleanPlanarCleanup cleanup,
        (ProtoFaceSectionImprint First, ProtoFaceSectionImprint Second)? imprints, CancellationToken cancellationToken)
    {
        if (cleanup.FaceGroups.Any(group => group.Count > 1 && group.Any(HasSourceFaceValues)))
            throw new NotSupportedException("The native radial order of a merged attributed planar face is required.");
        if (imprints is { } plan)
        {
            if (cleanup.Joins.Count != 0)
                throw new NotSupportedException("Planar edge joins following an imprint require the native merge order.");
            first = first.AfterImprint(plan.First);
            second = second.AfterImprint(plan.Second);
        }
        var faces = SelectOperands(first._faces, second._faces, boundary.Faces);
        var edges = CopyMissingValues(SelectOperands(first._edges, second._edges, boundary.Edges), second._edges, boundary.EdgeCopies);
        var vertices = CopyMissingValues(SelectOperands(first._vertices, second._vertices, boundary.Vertices),
            second._vertices, boundary.VertexCopies);

        var edgeGroupBySource = new Dictionary<int, int>();
        var edgeSources = new int[cleanup.EdgeGroups.Length];
        for (var i = 0; i < edgeSources.Length; i++)
        {
            var group = cleanup.EdgeGroups[i];
            edgeSources[i] = group[0];
            foreach (var edge in group)
                edgeGroupBySource.Add(edge, i);
        }
        var retainedVertices = cleanup.VertexSources.ToHashSet();
        var edits = new List<(BrepProvenanceEdit Edge, BrepProvenanceEdit Vertex)>();
        foreach (var join in cleanup.Joins)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = join.First;
            var b = join.Second;
            var aIsOther = boundary.Edges[a.Edge].Other;
            var bIsOther = boundary.Edges[b.Edge].Other;
            var group = edgeGroupBySource[a.Edge];
            if (aIsOther == bIsOther || group != edgeGroupBySource[b.Edge] || cleanup.EdgeGroups[group].Length != 2)
                throw new NotSupportedException("The native vertex-use order of the joined planar edges is required.");
            // The existing vertex uses precede those copied from the other face. Native
            // cleanup deletes the shorter edge, choosing the first use when lengths tie.
            var (deleted, survivor) = a.Length < b.Length || (a.Length == b.Length && !aIsOther) ? (a, b) : (b, a);
            if (!retainedVertices.Contains(deleted.FarVertex))
                throw new NotSupportedException("The native order of chained planar vertex merges is required.");
            edgeSources[group] = survivor.Edge;
            edits.Add((new(BrepProvenanceEditKind.Merge, deleted.Edge, survivor.Edge),
                new(BrepProvenanceEditKind.Merge, join.Vertex, deleted.FarVertex)));
        }

        foreach (var (edge, vertex) in edits)
        {
            edges = MergeAt(edges, edge);
            vertices = MergeAt(vertices, vertex);
        }
        return new(body, Select(faces, cleanup.FaceGroups.Select(group => group[0]).ToArray()),
            Select(edges, edgeSources), Select(vertices, cleanup.VertexSources));

        bool HasSourceFaceValues(int index)
        {
            var (other, source) = boundary.Faces[index];
            if (imprints is { } origins)
                source = (other ? origins.Second : origins.First).Edits!.GetFaceSource(source);
            return (other ? second : first)._faces.ContainsKey(source);
        }
    }

    private static BrepProvenance AfterPeriodicCleanup(Brep body, BrepProvenance first, BrepProvenance second,
        BrepBooleanBoundaryOrigins boundary, BrepBooleanPeriodicCleanup cleanup, CancellationToken cancellationToken)
    {
        var faces = SelectOperands(first._faces, second._faces, boundary.Faces);
        var edges = CopyMissingValues(SelectOperands(first._edges, second._edges, boundary.Edges), second._edges, boundary.EdgeCopies);
        var vertices = CopyMissingValues(SelectOperands(first._vertices, second._vertices, boundary.Vertices),
            second._vertices, boundary.VertexCopies);
        var farBreaks = new Dictionary<int, BrepPeriodicSeamBreak>();
        foreach (var cut in cleanup.Breaks)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var primary = edges.GetValueOrDefault(cut.CommonRim) ?? ImmutableDictionary<ulong, ICarried>.Empty;
            var other = second._edges.GetValueOrDefault(cut.OtherRim) ?? ImmutableDictionary<ulong, ICarried>.Empty;
            var primaryChild = SplitRimValues(primary);
            var otherChild = SplitRimValues(other);
            if (cut.JoinedWall)
            {
                if (vertices.TryGetValue(cut.OriginalVertex, out var value))
                    vertices = vertices.Remove(cut.OriginalVertex).SetItem(cut.ContinuedVertex, value);
                farBreaks.Add(cut.CommonRim, cut);
            }
            else
            {
                edges = edges.SetItem(cut.RetainedRim, FillMissingValues(primary, other))
                    .SetItem(cut.SplitRim, FillMissingValues(primaryChild, otherChild));
                if (second._vertices.TryGetValue(cut.OriginalVertex, out var value))
                    vertices = vertices.SetItem(cut.ContinuedVertex, value);
            }
        }
        foreach (var join in cleanup.Joins)
        {
            cancellationToken.ThrowIfCancellationRequested();
            faces = MergeAt(faces, join.Face);
            if (join.RebuiltSeam is { } replaced)
            {
                var far = farBreaks[join.CommonRim];
                if (edges.TryGetValue(far.ParentRim, out var rim))
                    edges = edges.SetItem(far.RetainedRim, rim)
                        .SetItem(far.SplitRim, Transfer(rim, null, BrepProvenanceEditKind.Split));
                if (faces.TryGetValue(join.Face.Target, out var original))
                {
                    var child = Transfer(original, null, BrepProvenanceEditKind.Split);
                    var joined = join.KeepRepairChild ? Transfer(original, child, BrepProvenanceEditKind.Merge)
                        : Transfer(child, original, BrepProvenanceEditKind.Merge);
                    faces = faces.SetItem(join.Face.Target, joined);
                }
                edges = edges.Remove(replaced);
            }
            edges = MergeAt(edges, join.Seam);
            vertices = MergeAt(vertices, join.Vertex);
        }
        return new(body, Select(faces, cleanup.FaceSources), Select(edges, cleanup.EdgeSources), Select(vertices, cleanup.VertexSources));

        static ImmutableDictionary<ulong, ICarried> SplitRimValues(ImmutableDictionary<ulong, ICarried> parent) =>
            Transfer(parent, Transfer(parent, null, BrepProvenanceEditKind.Split), BrepProvenanceEditKind.Split);
    }

    private BrepProvenance AfterImprint(ProtoFaceSectionImprint imprint)
    {
        var edits = imprint.Edits!;
        return ReferenceEquals(imprint.Body, Body) ? this :
            new(imprint.Body, ApplyEdits(_faces, edits.Faces), ApplyEdits(_edges, edits.Edges), _vertices);
    }

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> CopyMissingValues(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> destination,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> source,
        IReadOnlyList<(int Source, int Target)> pairs)
    {
        if (pairs.Count == 0 || source.IsEmpty)
            return destination;
        var working = destination.ToBuilder();
        foreach (var (from, to) in pairs)
            if (source.TryGetValue(from, out var values))
                working[to] = working.TryGetValue(to, out var current) ? FillMissingValues(current, values) : values;
        return working.ToImmutable();
    }

    private static ImmutableDictionary<ulong, ICarried> FillMissingValues(ImmutableDictionary<ulong, ICarried> target,
        ImmutableDictionary<ulong, ICarried> source) => target.AddRange(source.Where(entry => !target.ContainsKey(entry.Key)));

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> SelectOperands(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> first,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> second, (bool Other, int Index)[] sources)
    {
        var selected = ImmutableDictionary.CreateBuilder<int, ImmutableDictionary<ulong, ICarried>>();
        for (var i = 0; i < sources.Length; i++)
        {
            var (other, index) = sources[i];
            if ((other ? second : first).TryGetValue(index, out var values) && !values.IsEmpty)
                selected.Add(i, values);
        }
        return selected.ToImmutable();
    }
}

public sealed partial class Brep
{
    internal static Brep BooleanWithProvenance(Brep first, Brep second, BrepBooleanOperation operation, double? tolerance,
        CancellationToken cancellationToken, BrepBooleanTrace provenance) =>
        BooleanCore(first, second, operation, tolerance, cancellationToken, provenance: provenance);
}

internal sealed class BrepBooleanTrace
{
    internal int RetainedOperand { get; set; } = -1;
    internal (ProtoFaceSectionImprint First, ProtoFaceSectionImprint Second)? Imprints { get; set; }
    internal BrepBooleanBoundaryOrigins? Boundary { get; set; }
    internal BrepBooleanPlanarCleanup? PlanarCleanup { get; set; }
    internal BrepBooleanPeriodicCleanup? PeriodicCleanup { get; set; }
    internal (Brep Input, IReadOnlyList<BrepCleanupProvenanceStage> Stages)? RedundantCleanup { get; set; }
    internal BrepPlanarContactRestoration? RejoinedContact { get; set; }
    internal BrepTangentUnionSelection? TangentUnion { get; set; }
    internal bool CopyMatedBoundaryValues { get; set; }
}

internal sealed record BrepBooleanBoundaryOrigins((bool Other, int Index)[] Faces, (bool Other, int Index)[] Edges,
    (bool Other, int Index)[] Vertices, (bool Other, int Index)[] JointEdges, (bool Other, int Index)[] JointVertices,
    IReadOnlyList<(int Source, int Target)> EdgeCopies, IReadOnlyList<(int Source, int Target)> VertexCopies);

internal sealed record BrepBooleanPlanarCleanup(List<int>[] FaceGroups, int[][] EdgeGroups, int[] VertexSources,
    List<BrepPlanarBooleanJoin> Joins);

internal readonly record struct BrepPlanarBooleanJoin(int Vertex, BrepPlanarBooleanJoinSide First, BrepPlanarBooleanJoinSide Second);

internal readonly record struct BrepPlanarBooleanJoinSide(int Edge, int FarVertex, double Length);

internal sealed record BrepBooleanPeriodicCleanup(int[] FaceSources, int[] EdgeSources, int[] VertexSources,
    IReadOnlyList<BrepPeriodicBandJoin> Joins, IReadOnlyList<BrepPeriodicSeamBreak> Breaks);

internal readonly record struct BrepPeriodicBandJoin(BrepProvenanceEdit Face, BrepProvenanceEdit Seam, BrepProvenanceEdit Vertex,
    int ResultSeam, int? RebuiltSeam, bool KeepRepairChild, int CommonRim);

internal readonly record struct BrepPeriodicSeamBreak(int CommonRim, int OtherRim, int ParentRim, int RetainedRim, int SplitRim,
    int OriginalVertex, int ContinuedVertex, bool JoinedWall);
