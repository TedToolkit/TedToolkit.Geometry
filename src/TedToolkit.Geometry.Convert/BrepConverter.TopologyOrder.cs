// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/brep/record.rs::{split_shared,split_touching}.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Copies a body to a portable record and maps its entities back to the snapshot.</summary>
    /// <param name="body">The kernel snapshot to export.</param>
    /// <param name="splitTouchingSolids">Whether to separate shared edges and vertices at touching solids,
    /// pair the radial uses of a self-touching solid, and separate crowded sheet edges in supported whole-body sweeps.</param>
    /// <returns>The record with explicit radial uses and its correspondence to the snapshot.</returns>
    /// <remarks>Each copy carries the original geometry, interval, attributes and tolerance. The order maps each
    /// portable index back to the kernel entity, including indices assigned during canonical sweep export.</remarks>
    /// <exception cref="ArgumentException">The body has invalid portable geometry or topology.</exception>
    /// <exception cref="NotSupportedException">A support or material boundary cannot be represented in the selected mode.</exception>
    public static (BrepRecord Record, BrepRecordOrder Order) ToRecordWithOrder(Brep body, bool splitTouchingSolids = true)
    {
        var original = ToRecordCore(body, includeRadialUses: true);
        if (!splitTouchingSolids)
        {
            original = original.ReanchorRadialUses();
            return (original, IdentityOrder(original));
        }
        if (!body.SweepRecordFaceOrder.IsDefaultOrEmpty)
        {
            var source = body.SweepRecordScalePlaneCharts ? ScaleNativeSweepPlaneCharts(original) : original;
            if (WriteOrderedSweepRecord(source, body.SweepRecordFaceOrder) is { } swept)
                return swept;
        }
        var paired = TryPairCombinedExteriorShells(body, original, default);
        var (record, edges, vertices) = SeparateTouchingTopology((paired ?? original).ReanchorRadialUses());
        if (paired is not null)
            record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, new(record, FaceOrder(record), edges, vertices));
    }

    /// <summary>Constructs a kernel snapshot and maps every portable index to its kernel entity.</summary>
    /// <param name="record">The portable B-rep.</param>
    /// <param name="validateTopology">Whether to check closed loops and shell incidence.</param>
    /// <returns>The imported body and its entity correspondence.</returns>
    /// <exception cref="ArgumentException">The requested checks found invalid geometry data or topology.</exception>
    /// <exception cref="NotSupportedException">An encoded support cannot be evaluated by the kernel.</exception>
    public static (Brep Body, BrepRecordOrder Order) ToKernelWithOrder(BrepRecord record, bool validateTopology = false)
    {
        var body = ToKernel(record, validateTopology);
        return (body, IdentityOrder(record));
    }

    private static ImmutableArray<BrepFaceId> FaceOrder(BrepRecord record) =>
        [.. Enumerable.Range(0, record.Faces.Length).Select(index => new BrepFaceId(index))];

    private static BrepRecordOrder IdentityOrder(BrepRecord record) => new(record, FaceOrder(record),
        [.. Enumerable.Range(0, record.Edges.Length).Select(index => new BrepEdgeId(index))],
        [.. Enumerable.Range(0, record.Vertices.Length).Select(index => new BrepVertexId(index))]);

    private static (BrepRecord Record, ImmutableArray<BrepEdgeId> Edges, ImmutableArray<BrepVertexId> Vertices)
        SeparateTouchingTopology(BrepRecord source, IReadOnlyDictionary<EdgeUseReferenceRecord, int>? sheetTrimOrder = null)
    {
        source.ValidateStructure();
        var faceShell = new int[source.Faces.Length];
        var materialSide = new bool?[source.Faces.Length];
        var wireShell = new int[source.Edges.Length];
        var materialShell = new bool[source.Shells.Length];
        var listings = new int[source.Shells.Length];
        foreach (var region in source.Regions)
            foreach (var use in region.Shells)
                listings[use.Shell]++;
        Array.Fill(faceShell, -1);
        Array.Fill(wireShell, -1);
        foreach (var region in source.Regions)
            if (!region.IsExterior && !region.IsVoid)
                foreach (var use in region.Shells)
                {
                    if (listings[use.Shell] != 2)
                        continue;
                    materialShell[use.Shell] = true;
                    foreach (var side in source.Shells[use.Shell].Faces)
                    {
                        var reversed = side.IsReversed ^ use.IsReversed;
                        // Two material sides of one face stay shared in a topology-preserving export.
                        if (materialSide[side.Face] is bool existing && (faceShell[side.Face] != use.Shell || reversed != existing))
                            throw new NotSupportedException("Separation requires a unique material side of each face.");
                        faceShell[side.Face] = use.Shell;
                        materialSide[side.Face] = reversed;
                    }
                }
        for (var shell = 0; shell < source.Shells.Length; shell++)
        {
            foreach (var face in source.Shells[shell].Faces)
                if (faceShell[face.Face] < 0)
                    faceShell[face.Face] = shell;
            foreach (var edge in source.Shells[shell].WireEdges)
            {
                if (wireShell[edge] >= 0 && wireShell[edge] != shell)
                    throw new NotSupportedException("Separation requires a unique shell for each wire edge.");
                wireShell[edge] = shell;
            }
        }

        var vertices = source.Vertices.ToBuilder();
        var edges = source.Edges.ToBuilder();
        var loops = source.Loops.ToBuilder();
        var faces = source.Faces.ToBuilder();
        var shells = source.Shells.ToBuilder();
        var vertexSource = Enumerable.Range(0, vertices.Count).Select(index => new BrepVertexId(index)).ToList();
        var edgeSource = Enumerable.Range(0, edges.Count).Select(index => new BrepEdgeId(index)).ToList();
        var originalVertexShell = new int?[vertices.Count];
        var vertexCopies = new Dictionary<(int Vertex, int Shell), int>();
        var replacements = new Dictionary<(int Face, int Loop, int Trim), int>();
        for (var index = 0; index < source.Edges.Length; index++)
        {
            var edge = source.Edges[index];
            var uses = edge.Uses.GetValueOrDefault();
            if (uses.IsDefaultOrEmpty)
            {
                edges[index] = PlaceEdge(edge, wireShell[index]);
                continue;
            }

            var groups = uses.GroupBy(use => faceShell[use.Face]).ToArray();
            if (groups.Length != 1 && groups.Any(group => !IsMaterial(group.Key)))
                throw new NotSupportedException("A sheet shares an edge with another shell.");
            var keepIndex = true;
            foreach (var group in groups)
            {
                var cycle = group.ToArray();
                if (cycle.Length <= 2)
                    Put([.. cycle]);
                // SolidCore solidcore-convert/src/brep/record.rs::split_touching keeps two sheet
                // occurrences from the pre-canonical face/loop/trim walk, irrespective of radial order.
                else if (sheetTrimOrder is not null && cycle.All(use => !materialSide[use.Face].HasValue))
                {
                    var ordered = cycle.OrderBy(use => sheetTrimOrder[use]).ToArray();
                    Put([ordered[0], ordered[1]]);
                    foreach (var use in ordered.AsSpan(2))
                        Put([use]);
                }
                else
                {
                    var first = SelectRadialPairs(cycle, materialSide);
                    for (var i = 0; i < cycle.Length; i += 2)
                        Put([cycle[(first + i) % cycle.Length], cycle[(first + i + 1) % cycle.Length]]);
                }

                void Put(ImmutableArray<EdgeUseReferenceRecord> occurrences)
                {
                    var copy = PlaceEdge(edge with { Uses = occurrences }, group.Key);
                    if (keepIndex)
                    {
                        edges[index] = copy;
                        keepIndex = false;
                        return;
                    }
                    var copyIndex = edges.Count;
                    edges.Add(copy);
                    edgeSource.Add(new(index));
                    foreach (var use in occurrences)
                        replacements.Add((use.Face, use.LoopIndex, use.TrimIndex), copyIndex);
                }
            }
        }

        var loopUseCount = new int[source.Loops.Length];
        foreach (var face in source.Faces)
            foreach (var loop in face.Loops)
                loopUseCount[loop]++;
        for (var faceIndex = 0; faceIndex < source.Faces.Length; faceIndex++)
        {
            var face = source.Faces[faceIndex];
            var shell = faceShell[faceIndex];
            ImmutableArray<int>.Builder? faceLoops = null;
            for (var position = 0; position < face.Loops.Length; position++)
            {
                var index = face.Loops[position];
                var loop = source.Loops[index];
                var vertex = PlaceVertex(loop.Vertex, shell);
                ImmutableArray<TrimRecord>.Builder? trims = null;
                for (var trimIndex = 0; trimIndex < loop.Trims.Length; trimIndex++)
                {
                    var trim = loop.Trims[trimIndex];
                    var edge = replacements.TryGetValue((faceIndex, position, trimIndex), out var copy) ? copy : trim.Edge;
                    var singular = PlaceVertex(trim.SingularVertex, shell);
                    if (edge != trim.Edge || singular != trim.SingularVertex)
                        (trims ??= loop.Trims.ToBuilder())[trimIndex] = trim with { Edge = edge, SingularVertex = singular };
                }
                if (vertex == loop.Vertex && trims is null)
                    continue;
                var replaced = loop with { Vertex = vertex, Trims = trims?.MoveToImmutable() ?? loop.Trims };
                if (loopUseCount[index] == 1)
                    loops[index] = replaced;
                else
                {
                    (faceLoops ??= face.Loops.ToBuilder())[position] = loops.Count;
                    loops.Add(replaced);
                }
            }
            if (faceLoops is not null)
                faces[faceIndex] = face with { Loops = faceLoops.MoveToImmutable() };
        }
        for (var shell = 0; shell < source.Shells.Length; shell++)
            if (shells[shell].Vertex is int vertex)
                shells[shell] = shells[shell] with { Vertex = PlaceVertex(vertex, shell) };

        if (vertexCopies.Count == 0 && replacements.Count == 0)
            return (source, [.. edgeSource], [.. vertexSource]);
        var record = source with { Edges = edges.ToImmutable(), Vertices = vertices.ToImmutable(), Loops = loops.ToImmutable(),
            Faces = faces.ToImmutable(), Shells = shells.ToImmutable() };
        record = record.ReanchorRadialUses();
        record.ValidateStructure();
        return (record, [.. edgeSource], [.. vertexSource]);

        bool IsMaterial(int shell) => shell >= 0 && materialShell[shell];

        EdgeRecord PlaceEdge(EdgeRecord edge, int shell) => edge with
        {
            StartVertex = PlaceVertex(edge.StartVertex, shell),
            EndVertex = PlaceVertex(edge.EndVertex, shell),
        };

        int? PlaceVertex(int? index, int shell)
        {
            if (index is not int vertex || shell < 0)
                return index;
            var current = originalVertexShell[vertex];
            if (!current.HasValue || current == shell)
            {
                originalVertexShell[vertex] = shell;
                return vertex;
            }
            if (!IsMaterial(current.Value) || !IsMaterial(shell))
                throw new NotSupportedException("A sheet or lower-dimensional shell shares a vertex with another shell.");
            if (vertexCopies.TryGetValue((vertex, shell), out var copy))
                return copy;
            copy = vertices.Count;
            vertices.Add(source.Vertices[vertex]);
            vertexSource.Add(new(vertex));
            vertexCopies.Add((vertex, shell), copy);
            return copy;
        }
    }

    private static int SelectRadialPairs(EdgeUseReferenceRecord[] cycle, bool?[] materialSide)
    {
        if ((cycle.Length & 1) != 0 || cycle.Any(use => !materialSide[use.Face].HasValue))
            throw new NotSupportedException("A touching edge requires alternating material and empty sectors.");
        for (var i = 0; i < cycle.Length; i++)
        {
            var a = cycle[i];
            var b = cycle[(i + 1) % cycle.Length];
            if (MaterialAfter(a) == MaterialAfter(b))
                throw new NotSupportedException("A touching edge requires alternating material and empty sectors.");
        }
        var start = MaterialAfter(cycle[0]) ? 0 : 1;
        return UniqueFacesPerCopy(start) || !UniqueFacesPerCopy(1 - start) ? start : 1 - start;

        bool MaterialAfter(EdgeUseReferenceRecord use) => materialSide[use.Face] == use.IsUpper;

        bool UniqueFacesPerCopy(int first)
        {
            var pairOfFace = new Dictionary<int, int>();
            for (var i = 0; i < cycle.Length; i++)
            {
                var face = cycle[(first + i) % cycle.Length].Face;
                var pair = i / 2;
                if (!pairOfFace.TryAdd(face, pair) && pairOfFace[face] != pair)
                    return false;
            }
            return true;
        }
    }
}
