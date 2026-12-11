// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the application attribute rules in solidcore-ops/src/provenance.rs.

using System.Collections.Concurrent;
using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An immutable application value carried by B-rep topology.</summary>
/// <typeparam name="TSelf">The immutable value type registered under this attribute ID.</typeparam>
/// <remarks>A null rule result leaves the destination unchanged. Implementations must be safe to
/// share between snapshots and may be called concurrently by separate operations.</remarks>
public interface IBrepProvenance<TSelf> where TSelf : class, IBrepProvenance<TSelf>
{
    /// <summary>The stable application attribute ID, at least <see cref="BrepProvenance.FirstApplicationId"/>.</summary>
    static abstract ulong Id { get; }

    /// <summary>Determines what a new child of this entity carries.</summary>
    TSelf? Split(TSelf? child);

    /// <summary>Determines what the surviving entity carries when this entity merges into it.</summary>
    TSelf? Merge(TSelf? survivor);

    /// <summary>Determines what the retained entity carries when this entity is found to coincide with it.</summary>
    TSelf? Coincident(TSelf? survivor);
}

/// <summary>Application attributes on the faces, edges, and vertices of one immutable B-rep snapshot.</summary>
/// <remarks>Each entity may carry several registered kinds of value. Attachments and geometry edits
/// return new snapshots. The values stay in memory alongside the geometry.</remarks>
public sealed partial class BrepProvenance
{
    /// <summary>The first ID available to applications. Lower IDs are reserved by SolidCore.</summary>
    public const ulong FirstApplicationId = 10_000;

    private static readonly ConcurrentDictionary<ulong, Type> Registrations = new();
    private readonly ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> _faces;
    private readonly ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> _edges;
    private readonly ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> _vertices;

    /// <summary>Starts with no application attributes on the supplied snapshot.</summary>
    /// <param name="body">The body whose IDs identify the attachment sites.</param>
    public BrepProvenance(Brep body) : this(body ?? throw new ArgumentNullException(nameof(body)),
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>>.Empty,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>>.Empty,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>>.Empty) { }

    private BrepProvenance(Brep body, ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> faces,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> edges,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> vertices) =>
        (Body, _faces, _edges, _vertices) = (body, faces, edges, vertices);

    /// <summary>The geometry and topology addressed by this snapshot.</summary>
    public Brep Body { get; }

    /// <summary>Copies the topology and carries its immutable values to the same entity indices.</summary>
    public BrepProvenance Copy() => new(Body.Copy(), _faces, _edges, _vertices);

    /// <summary>Transforms the body and carries its application attributes to the corresponding topology.</summary>
    /// <param name="transform">The finite, nonsingular model-space transformation.</param>
    /// <returns>The transformed snapshot, or this instance for the identity.</returns>
    /// <remarks>Face, edge, and vertex IDs and their immutable application values are retained, including under reflection.</remarks>
    /// <exception cref="ArgumentException">The affine coefficients are nonfinite or the linear map is singular.</exception>
    /// <exception cref="ArithmeticException">A mapped geometry value exceeds the finite range.</exception>
    public BrepProvenance Transform(Transform3d transform)
    {
        var body = Body.Transform(transform);
        return ReferenceEquals(body, Body) ? this : new(body, _faces, _edges, _vertices);
    }

    /// <summary>Assembles application snapshots in input order and preserves their separate topology and values.</summary>
    /// <param name="sources">The snapshots to assemble. Repeated references to the same snapshot are included once.</param>
    /// <returns>The assembled geometry and its remapped application values.</returns>
    /// <exception cref="ArgumentNullException">A supplied snapshot is null.</exception>
    /// <exception cref="ArgumentException">The assembly contains no faces.</exception>
    public static BrepProvenance Gather(ReadOnlySpan<BrepProvenance> sources)
    {
        var bodies = new List<Brep>(sources.Length);
        var gathered = new HashSet<BrepProvenance>(ReferenceEqualityComparer.Instance);
        var faces = ImmutableDictionary.CreateBuilder<int, ImmutableDictionary<ulong, ICarried>>();
        var edges = ImmutableDictionary.CreateBuilder<int, ImmutableDictionary<ulong, ICarried>>();
        var vertices = ImmutableDictionary.CreateBuilder<int, ImmutableDictionary<ulong, ICarried>>();
        var (faceOffset, edgeOffset, vertexOffset) = (0, 0, 0);
        foreach (var source in sources)
        {
            ArgumentNullException.ThrowIfNull(source);
            if (!gathered.Add(source))
                continue;
            foreach (var (i, values) in source._faces)
                faces.Add(faceOffset + i, values);
            foreach (var (i, values) in source._edges)
                edges.Add(edgeOffset + i, values);
            foreach (var (i, values) in source._vertices)
                vertices.Add(vertexOffset + i, values);
            bodies.Add(source.Body);
            faceOffset += source.Body.Faces.Length;
            edgeOffset += source.Body.Edges.Length;
            vertexOffset += source.Body.Vertices.Length;
        }
        if (faceOffset == 0)
            throw new ArgumentException("An assembly requires at least one face.", nameof(sources));
        var body = BrepStitcher.Compose(bodies.ToArray(), preserveRadialOrder: true);
        return new(body, faces.ToImmutable(), edges.ToImmutable(), vertices.ToImmutable());
    }

    /// <summary>Transfers attributes from a completely coincident planar solid onto this snapshot.</summary>
    /// <param name="other">The coincident solid whose entity values supply the rules.</param>
    /// <param name="tolerance">The finite positive distance for matching faces and edges.</param>
    /// <param name="cancellationToken">Cancels the correspondence search.</param>
    /// <returns>The original topology with the application values returned by the coincidence rules.</returns>
    /// <exception cref="ArgumentNullException">The other snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A complete same-sided planar correspondence cannot be certified.</exception>
    public BrepProvenance CombineCoincident(BrepProvenance other, double tolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        var (faces, edges, vertices) = Body.ReadCoincidentProvenancePairs(other.Body, tolerance, cancellationToken,
            matchVertices: !other._vertices.IsEmpty);
        return ReferenceEquals(this, other) ? this : new(Body,
            TransferAll(other._faces, _faces, faces), TransferAll(other._edges, _edges, edges),
            TransferAll(other._vertices, _vertices, vertices));
    }

    /// <summary>Removes redundant topology and applies merge rules to surviving faces and edges.</summary>
    /// <param name="keepEdges">Edge IDs in this snapshot to retain, including their endpoints.</param>
    /// <param name="keepVertices">Vertex IDs in this snapshot to retain.</param>
    /// <param name="cancellationToken">Cancels topology reconstruction before application rules run.</param>
    /// <returns>The cleaned snapshot with remapped values, or this instance when no topology changes.</returns>
    /// <remarks>Merge rules see the survivor's value as updated by earlier merges. Remaining vertices
    /// keep their values after compaction. Values on deleted entities with no counterpart are discarded.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A retained ID is outside this snapshot.</exception>
    /// <exception cref="NotSupportedException">An edit cannot identify the origins of its output topology.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepProvenance RemoveRedundantTopology(ReadOnlySpan<BrepEdgeId> keepEdges = default,
        ReadOnlySpan<BrepVertexId> keepVertices = default, CancellationToken cancellationToken = default)
    {
        if (_faces.IsEmpty && _edges.IsEmpty && _vertices.IsEmpty)
        {
            var cleaned = Body.RemoveRedundantTopology(keepEdges, keepVertices, cancellationToken);
            return ReferenceEquals(cleaned, Body) ? this : new(cleaned, _faces, _edges, _vertices);
        }

        var stages = new List<BrepCleanupProvenanceStage>();
        var body = Body.RemoveRedundantTopologyWithProvenance(keepEdges, keepVertices, stages, cancellationToken);
        return AfterRedundantCleanup(body, stages, cancellationToken);
    }

    private BrepProvenance AfterRedundantCleanup(Brep body, IReadOnlyList<BrepCleanupProvenanceStage> stages,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var faces = _faces;
        var edges = _edges;
        var vertices = _vertices;
        foreach (var stage in stages)
        {
            cancellationToken.ThrowIfCancellationRequested();
            faces = Select(MergeAt(faces, stage.FaceMerge), stage.FaceSources);
            edges = Select(MergeAt(edges, stage.EdgeMerge), stage.EdgeSources);
            vertices = Select(MergeAt(vertices, stage.VertexMerge), stage.VertexSources);
        }
        return stages.Count == 0 ? this : new(body, faces, edges, vertices);
    }

    /// <summary>Removes selected faces and preserves the values on the remaining entities.</summary>
    /// <param name="faces">From one to 100,000 distinct face IDs from this snapshot.</param>
    /// <param name="cancellationToken">Cancels topology reconstruction.</param>
    /// <returns>The compacted snapshot with values attached to their surviving entities.</returns>
    /// <exception cref="ArgumentException">The selection is empty, too large, or contains repeated IDs.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is outside this snapshot.</exception>
    /// <exception cref="InvalidOperationException">No faces would remain.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepProvenance RemoveFaces(ReadOnlySpan<BrepFaceId> faces, CancellationToken cancellationToken = default) =>
        RemoveFaces(faces, out _, out _, out _, cancellationToken);

    internal BrepProvenance RemoveFaces(ReadOnlySpan<BrepFaceId> faces, out int[] faceSources,
        out int[] edgeSources, out int[] vertexSources, CancellationToken cancellationToken)
    {
        var body = Body.RemoveFacesWithMaps(faces, out var edgeMap, out var vertexMap, out var keptFaces, cancellationToken);
        faceSources = Enumerable.Range(0, keptFaces.Length).Where(i => keptFaces[i]).ToArray();
        edgeSources = new int[body.Edges.Length];
        foreach (var (source, target) in edgeMap)
            edgeSources[target.Index] = source.Index;
        vertexSources = new int[body.Vertices.Length];
        foreach (var (source, target) in vertexMap)
            vertexSources[target.Index] = source.Index;
        return SelectTopology(body, faceSources, edgeSources, vertexSources);
    }

    /// <summary>Copies selected faces, offsets them independently, and sews them with their application values.</summary>
    /// <param name="faces">Distinct face IDs in the desired assembly order.</param>
    /// <param name="distance">The signed offset, with magnitude at most 1e6. Zero copies and sews the faces.</param>
    /// <param name="tolerance">The finite positive distance for sewing the offset faces.</param>
    /// <returns>The resulting snapshot and whether it closes as a manifold solid.</returns>
    /// <remarks>A source edge used by two copied faces supplies its value to both copies.
    /// When a rectangular conical rim collapses, the first copied value of each kind remains on the apex.
    /// Subsequent sewing runs the rules for the splits and merges it makes.</remarks>
    /// <exception cref="ArgumentException">The face selection is empty, repeated, or outside this snapshot.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An offset cannot be certified regular.</exception>
    /// <exception cref="NotSupportedException">The offset is unsupported or a detached face edit lacks exact application events.</exception>
    public (BrepProvenance Result, bool IsClosed) OffsetSurfaces(ReadOnlySpan<BrepFaceId> faces, double distance, double tolerance)
    {
        if (_faces.IsEmpty && _edges.IsEmpty && _vertices.IsEmpty)
        {
            var (body, closed) = Body.OffsetSurfaces(faces, distance, tolerance);
            return (new(body, _faces, _edges, _vertices), closed);
        }
        var (gathered, faceSources, edgeSources, vertexSources, vertexCopies) =
            Body.GatherOffsetSurfacesWithProvenance(faces, distance, tolerance, trackVertexOrigins: !_vertices.IsEmpty);
        var vertices = Select(_vertices, vertexSources);
        foreach (var (source, target) in vertexCopies)
            if (_vertices.TryGetValue(source, out var additional))
            {
                var values = vertices.GetValueOrDefault(target) ?? ImmutableDictionary<ulong, ICarried>.Empty;
                foreach (var (id, value) in additional)
                    if (!values.ContainsKey(id))
                        values = values.Add(id, value);
                vertices = vertices.SetItem(target, values);
            }
        var tagged = new BrepProvenance(gathered, Select(_faces, faceSources), Select(_edges, edgeSources), vertices);
        return BrepStitcher.StitchWithProvenance(tagged, tolerance);
    }

    /// <summary>Attaches or replaces a value of the supplied kind on a face.</summary>
    /// <exception cref="ArgumentException">Another payload type is registered under the same ID.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face or application attribute ID is out of range.</exception>
    public BrepProvenance WithFace<T>(BrepFaceId face, T value) where T : class, IBrepProvenance<T> =>
        new(Body, Attach(_faces, face.Index, Body.Faces.Length, value), _edges, _vertices);

    /// <summary>Attaches or replaces a value of the supplied kind on an edge.</summary>
    /// <exception cref="ArgumentException">Another payload type is registered under the same ID.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge or application attribute ID is out of range.</exception>
    public BrepProvenance WithEdge<T>(BrepEdgeId edge, T value) where T : class, IBrepProvenance<T> =>
        new(Body, _faces, Attach(_edges, edge.Index, Body.Edges.Length, value), _vertices);

    /// <summary>Attaches or replaces a value of the supplied kind on a vertex.</summary>
    /// <exception cref="ArgumentException">Another payload type is registered under the same ID.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The vertex or application attribute ID is out of range.</exception>
    public BrepProvenance WithVertex<T>(BrepVertexId vertex, T value) where T : class, IBrepProvenance<T> =>
        new(Body, _faces, _edges, Attach(_vertices, vertex.Index, Body.Vertices.Length, value));

    /// <summary>Reads the value of the supplied kind on a face, or null when it carries none.</summary>
    public T? GetFace<T>(BrepFaceId face) where T : class, IBrepProvenance<T> => Read<T>(_faces, face.Index, Body.Faces.Length);

    /// <summary>Reads the value of the supplied kind on an edge, or null when it carries none.</summary>
    public T? GetEdge<T>(BrepEdgeId edge) where T : class, IBrepProvenance<T> => Read<T>(_edges, edge.Index, Body.Edges.Length);

    /// <summary>Reads the value of the supplied kind on a vertex, or null when it carries none.</summary>
    public T? GetVertex<T>(BrepVertexId vertex) where T : class, IBrepProvenance<T> => Read<T>(_vertices, vertex.Index, Body.Vertices.Length);

    internal BrepProvenance AfterStitch(Brep body, int[] faceSources, IReadOnlyList<BrepStitchProvenanceStage> stages)
    {
        var edges = _edges;
        var vertices = _vertices;
        foreach (var stage in stages)
        {
            edges = ApplyEdits(edges, stage.EdgeEdits, stage.EdgeSources);
            vertices = ApplyEdits(vertices, stage.VertexEdits, stage.VertexSources);
        }
        return new(body, Select(_faces, faceSources), edges, vertices);
    }

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> ApplyEdits(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> table,
        IReadOnlyList<BrepProvenanceEdit> edits, int[]? sources = null)
    {
        if (table.IsEmpty)
            return table;
        var working = table.ToBuilder();
        foreach (var edit in edits)
            if (working.TryGetValue(edit.Source, out var from))
                working[edit.Target] = Transfer(from, working.GetValueOrDefault(edit.Target), edit.Kind);
        return sources is null ? working.ToImmutable() : Select(working, sources);
    }

    private BrepProvenance SelectTopology(Brep body, int[] faceSources, int[] edgeSources, int[] vertexSources) =>
        new(body, Select(_faces, faceSources), Select(_edges, edgeSources), Select(_vertices, vertexSources));

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> Attach<T>(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> table, int index, int count, T value)
        where T : class, IBrepProvenance<T>
    {
        ValidateIndex(index, count);
        ArgumentNullException.ThrowIfNull(value);
        var id = ReadId<T>();
        if (Registrations.GetOrAdd(id, typeof(T)) != typeof(T))
            throw new ArgumentException("Another provenance type has registered this application attribute ID.", nameof(value));
        var attributes = table.GetValueOrDefault(index) ?? ImmutableDictionary<ulong, ICarried>.Empty;
        return table.SetItem(index, attributes.SetItem(id, new Carried<T>(value)));
    }

    private static T? Read<T>(ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> table, int index, int count)
        where T : class, IBrepProvenance<T>
    {
        ValidateIndex(index, count);
        var id = ReadId<T>();
        return table.GetValueOrDefault(index)?.GetValueOrDefault(id) is Carried<T> value ? value.Value : null;
    }

    private static void ValidateIndex(int index, int count)
    {
        if ((uint)index >= count)
            throw new ArgumentOutOfRangeException(nameof(index));
    }

    private static ulong ReadId<T>() where T : class, IBrepProvenance<T>
    {
        var id = T.Id;
        if (id < FirstApplicationId)
            throw new ArgumentOutOfRangeException(nameof(T), "The provenance attribute ID is reserved.");
        return id;
    }

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> Select(
        IReadOnlyDictionary<int, ImmutableDictionary<ulong, ICarried>> table, int[] sources)
    {
        var result = ImmutableDictionary.CreateBuilder<int, ImmutableDictionary<ulong, ICarried>>();
        for (var i = 0; i < sources.Length; i++)
            if (table.TryGetValue(sources[i], out var values) && !values.IsEmpty)
                result.Add(i, values);
        return result.ToImmutable();
    }

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> MergeAt(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> table, BrepProvenanceEdit? edit) =>
        edit is { } merge && table.TryGetValue(merge.Source, out var source)
            ? table.SetItem(merge.Target, Transfer(source, table.GetValueOrDefault(merge.Target), merge.Kind))
            : table;

    private static ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> TransferAll(
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> source,
        ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>> target, IReadOnlyList<(int Source, int Target)> pairs)
    {
        var result = target.ToBuilder();
        foreach (var (from, to) in pairs)
            if (source.TryGetValue(from, out var attributes))
                result[to] = Transfer(attributes, result.GetValueOrDefault(to), BrepProvenanceEditKind.Coincident);
        return result.ToImmutable();
    }

    private static ImmutableDictionary<ulong, ICarried> Transfer(ImmutableDictionary<ulong, ICarried> source,
        ImmutableDictionary<ulong, ICarried>? target, BrepProvenanceEditKind kind)
    {
        var result = target ?? ImmutableDictionary<ulong, ICarried>.Empty;
        foreach (var (id, value) in source)
            if (value.Transfer(kind, result.GetValueOrDefault(id)) is { } replacement)
                result = result.SetItem(id, replacement);
        return result;
    }

    private interface ICarried
    {
        object ApplicationValue { get; }
        ICarried? Transfer(BrepProvenanceEditKind kind, ICarried? destination);
    }

    private sealed record Carried<T>(T Value) : ICarried where T : class, IBrepProvenance<T>
    {
        object ICarried.ApplicationValue => Value;
        public ICarried? Transfer(BrepProvenanceEditKind kind, ICarried? destination)
        {
            var current = (destination as Carried<T>)?.Value;
            var update = kind switch
            {
                BrepProvenanceEditKind.Split => Value.Split(current),
                BrepProvenanceEditKind.Merge => Value.Merge(current),
                BrepProvenanceEditKind.Coincident => Value.Coincident(current),
                _ => throw new ArgumentOutOfRangeException(nameof(kind)),
            };
            return update is null ? null : new Carried<T>(update);
        }
    }
}

internal enum BrepProvenanceEditKind { Split, Merge, Coincident }
internal readonly record struct BrepProvenanceEdit(BrepProvenanceEditKind Kind, int Source, int Target);
internal sealed record BrepStitchProvenanceStage(IReadOnlyList<BrepProvenanceEdit> EdgeEdits, int[] EdgeSources,
    IReadOnlyList<BrepProvenanceEdit> VertexEdits, int[] VertexSources);
internal sealed record BrepCleanupProvenanceStage(int[] FaceSources, int[] EdgeSources, int[] VertexSources,
    BrepProvenanceEdit? FaceMerge, BrepProvenanceEdit? EdgeMerge, BrepProvenanceEdit? VertexMerge);
