// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts history composition in solidcore-record/src/brep/history.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>How a result face relates to its original geometry.</summary>
public enum BrepHistoryChange
{
    /// <summary>The original face was kept.</summary>
    Kept,
    /// <summary>One source face was changed.</summary>
    Modified,
    /// <summary>The source also occurs in other result faces.</summary>
    Split,
    /// <summary>Several sources were joined.</summary>
    Merged,
    /// <summary>The operation made the face.</summary>
    Generated,
}

/// <summary>Source origins and change of a result face in canonical B-rep order.</summary>
public sealed record BrepFaceHistory(ImmutableArray<BrepHistoryFaceOrigin> Origins, BrepHistoryChange Change);

/// <summary>Result face indices incident to an edge and the edge's source origins.</summary>
public sealed record BrepEdgeHistory(ImmutableArray<int> Faces, ImmutableArray<BrepHistoryEdgeOrigin> Origins);

/// <summary>The number of face and edge entries in a B-rep record.</summary>
public readonly record struct BrepHistoryCounts(int Faces, int Edges);

/// <summary>Exact lineage of the faces and edges of a B-rep result, in record order.</summary>
public sealed class BrepHistory
{
    /// <summary>Creates a history for an ordered list of body operands.</summary>
    /// <param name="operandCount">The number of body operands.</param>
    /// <param name="faces">One entry for each result face.</param>
    /// <param name="edges">One entry for each result edge.</param>
    /// <exception cref="ArgumentException">The operand count or an entry array is invalid.</exception>
    public BrepHistory(int operandCount, ImmutableArray<BrepFaceHistory> faces, ImmutableArray<BrepEdgeHistory> edges)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(operandCount);
        if (faces.IsDefault || edges.IsDefault || faces.Any(face => face is null || face.Origins.IsDefault || !Enum.IsDefined(face.Change)) ||
            edges.Any(edge => edge is null || edge.Faces.IsDefault || edge.Origins.IsDefault || edge.Origins.Any(origin => origin is null)))
            throw new ArgumentException("History requires initialized face and edge arrays.");
        OperandCount = operandCount;
        Faces = faces;
        Edges = edges;
    }

    /// <summary>The size of the operand list.</summary>
    public int OperandCount { get; }
    /// <summary>The face lineage in result order.</summary>
    public ImmutableArray<BrepFaceHistory> Faces { get; }
    /// <summary>The edge lineage in result order.</summary>
    public ImmutableArray<BrepEdgeHistory> Edges { get; }

    /// <summary>Checks entry counts and origin indices against the result and its operands.</summary>
    /// <exception cref="ArgumentException">An entry count or origin reference is inconsistent with the supplied topology.</exception>
    public void ValidateCounts(BrepHistoryCounts result, ReadOnlySpan<BrepHistoryCounts> operands)
    {
        if (OperandCount != operands.Length || Faces.Length != result.Faces || Edges.Length != result.Edges)
            throw new ArgumentException("History counts do not match the supplied topology.");
        foreach (var count in operands)
            if (count.Faces < 0 || count.Edges < 0)
                throw new ArgumentException("Operand counts must be nonnegative.", nameof(operands));
        foreach (var face in Faces)
            CheckFaceOrigins(face.Origins.AsSpan(), operands);
        foreach (var edge in Edges)
        {
            foreach (var face in edge.Faces)
                if ((uint)face >= (uint)result.Faces)
                    throw new ArgumentException("An edge refers to a face outside the result.");
            foreach (var origin in edge.Origins)
                switch (origin)
                {
                    case BrepHistoryEdgeOrigin.Edge e when (uint)e.OperandIndex >= (uint)operands.Length ||
                        (uint)e.EdgeIndex >= (uint)operands[e.OperandIndex].Edges:
                        throw new ArgumentException("An edge origin lies outside its operand.");
                    case BrepHistoryEdgeOrigin.Meeting meeting:
                        CheckFaceOrigins(meeting.First.Origins.AsSpan(), operands);
                        CheckFaceOrigins(meeting.Second.Origins.AsSpan(), operands);
                        break;
                }
        }
    }

    private static void CheckFaceOrigins(ReadOnlySpan<BrepHistoryFaceOrigin> origins, ReadOnlySpan<BrepHistoryCounts> operands)
    {
        foreach (var origin in origins)
            if (origin.OperandIndex is int index && ((uint)index >= (uint)operands.Length || origin.Index >=
                (origin.Kind == BrepHistoryFaceOriginKind.Edge ? operands[index].Edges : operands[index].Faces)))
                throw new ArgumentException("A face origin lies outside its operand.");
    }

    /// <summary>Replaces one operand with the operation that produced it.</summary>
    /// <param name="operandIndex">The outer operand to replace.</param>
    /// <param name="inner">The history that produced that operand. Its operands take the replaced position.</param>
    /// <returns>The composed lineage in the original result order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The operand index is absent.</exception>
    /// <exception cref="InvalidOperationException">A source index is absent or its lineage cannot be expressed.</exception>
    public BrepHistory SubstituteOperand(int operandIndex, BrepHistory inner)
    {
        ArgumentNullException.ThrowIfNull(inner);
        if ((uint)operandIndex >= (uint)OperandCount)
            throw new ArgumentOutOfRangeException(nameof(operandIndex));
        var delta = inner.OperandCount - 1;
        var count = checked(OperandCount + delta);
        var substitution = new Substitution(
            index => index == operandIndex ? (inner, operandIndex) : null,
            index => index < operandIndex ? index : checked(index + delta));
        return ApplySubstitution(count, substitution.MapFace, substitution);
    }

    /// <summary>Replaces every operand with its originating history in one pass.</summary>
    /// <param name="operands">The history of each operand in outer operand order. Their operand lists are concatenated.</param>
    /// <returns>The composed lineage in the original result order.</returns>
    /// <exception cref="ArgumentException">The number of histories differs from the outer operand count or an entry is null.</exception>
    /// <exception cref="InvalidOperationException">A source index is absent or its lineage cannot be expressed.</exception>
    public BrepHistory SubstituteOperands(ReadOnlySpan<BrepHistory> operands)
    {
        if (operands.Length != OperandCount)
            throw new ArgumentException("The number of histories must equal the operand count.", nameof(operands));
        if (operands.IsEmpty)
            return this;
        var histories = operands.ToArray();
        var offsets = new int[histories.Length];
        var count = 0;
        for (var i = 0; i < histories.Length; i++)
        {
            var history = histories[i] ?? throw new ArgumentException("An operand history is null.", nameof(operands));
            offsets[i] = count;
            count = checked(count + history.OperandCount);
        }
        var substitution = new Substitution(
            index => (uint)index < (uint)histories.Length ? (histories[index], offsets[index]) : null,
            index => checked(index - histories.Length + count));
        return ApplySubstitution(count, face => substitution.MapFaceAfterSteps(face, histories.Length), substitution);
    }

    private BrepHistory ApplySubstitution(int count, Func<BrepFaceHistory, BrepFaceHistory> mapFace, Substitution substitution)
    {
        var faces = ImmutableArray.CreateBuilder<BrepFaceHistory>(Faces.Length);
        foreach (var face in Faces)
            faces.Add(mapFace(face));
        MarkSharedSplits(faces);
        var edges = ImmutableArray.CreateBuilder<BrepEdgeHistory>(Edges.Length);
        foreach (var edge in Edges)
            edges.Add(substitution.MapEdge(edge));
        return new(count, faces.MoveToImmutable(), edges.MoveToImmutable());
    }

    private static BrepHistoryChange ComposedChange(BrepHistoryChange before, bool kept, int origins, bool fromFace) =>
        before == BrepHistoryChange.Generated || !fromFace ? BrepHistoryChange.Generated :
        origins > 1 ? BrepHistoryChange.Merged : kept ? BrepHistoryChange.Kept : BrepHistoryChange.Modified;

    private sealed class Substitution(Func<int, (BrepHistory History, int Offset)?> inner, Func<int, int> outer)
    {
        private static BrepFaceHistory InnerFace(BrepHistory history, int index) =>
            (uint)index < (uint)history.Faces.Length ? history.Faces[index]
                : throw new InvalidOperationException("A face origin lies outside the substituted result.");

        private static BrepEdgeHistory InnerEdge(BrepHistory history, int index) =>
            (uint)index < (uint)history.Edges.Length ? history.Edges[index]
                : throw new InvalidOperationException("An edge origin lies outside the substituted result.");

        private (IEnumerable<BrepHistoryFaceOrigin> Origins, bool Kept) MapOrigin(BrepHistoryFaceOrigin origin)
        {
            if (origin.OperandIndex is not int operand || inner(operand) is not { } replacement)
                return ([origin.MapOperand(outer)], true);
            int Lift(int index) => checked(replacement.Offset + index);
            switch (origin.Kind)
            {
                case BrepHistoryFaceOriginKind.Face:
                    var face = InnerFace(replacement.History, origin.Index);
                    return (face.Origins.Select(source => source.MapOperand(Lift)), face.Change == BrepHistoryChange.Kept);
                case BrepHistoryFaceOriginKind.Offset:
                    var faces = InnerFace(replacement.History, origin.Index).Origins;
                    if (faces is [{ Kind: BrepHistoryFaceOriginKind.Face, OperandIndex: int sourceOperand } source])
                        return ([BrepHistoryFaceOrigin.Offset(Lift(sourceOperand), source.Index)], true);
                    throw new InvalidOperationException("An offset origin requires exactly one substituted source face.");
                case BrepHistoryFaceOriginKind.Edge:
                    var edges = InnerEdge(replacement.History, origin.Index).Origins;
                    if (edges.IsEmpty || edges.Any(edge => edge is not BrepHistoryEdgeOrigin.Edge))
                        throw new InvalidOperationException("A blend origin requires a substituted edge derived from operand edges.");
                    return (edges.Cast<BrepHistoryEdgeOrigin.Edge>().Select(edge =>
                        BrepHistoryFaceOrigin.Edge(Lift(edge.OperandIndex), edge.EdgeIndex)), true);
                default:
                    throw new InvalidOperationException("Only body origins can refer to a substituted operand.");
            }
        }

        internal BrepFaceHistory MapFace(BrepFaceHistory face)
        {
            var origins = new SortedSet<BrepHistoryFaceOrigin>();
            var kept = face.Change == BrepHistoryChange.Kept;
            foreach (var origin in face.Origins)
            {
                var mapped = MapOrigin(origin);
                origins.UnionWith(mapped.Origins);
                kept &= mapped.Kept;
            }
            return new([..origins], ComposedChange(face.Change, kept, origins.Count,
                origins.Any(origin => origin.Kind == BrepHistoryFaceOriginKind.Face)));
        }

        internal BrepFaceHistory MapFaceAfterSteps(BrepFaceHistory face, int operandCount)
        {
            // Reproduce the face change at each relevant last-to-first substitution. The final
            // origins use lifted indices throughout, and the last shared-origin pass marks splits.
            int Step(BrepHistoryFaceOrigin origin) => origin.OperandIndex is int operand &&
                (uint)operand < (uint)operandCount ? operand : -1;
            static bool IsFace(BrepHistoryFaceOrigin origin) => origin.Kind == BrepHistoryFaceOriginKind.Face;

            var distinct = face.Origins.Distinct().ToArray();
            var pending = distinct.Where(origin => Step(origin) >= 0).OrderByDescending(Step).ToArray();
            var origins = new SortedSet<BrepHistoryFaceOrigin>();
            foreach (var origin in distinct.Where(origin => Step(origin) < 0))
                origins.UnionWith(MapOrigin(origin).Origins);

            var mappedFaces = origins.Count(IsFace);
            var pendingFaces = pending.Count(IsFace);
            var done = 0;
            var change = face.Change;
            if (pending.Length == 0 || Step(pending[0]) != operandCount - 1)
                change = ComposedChange(change, change == BrepHistoryChange.Kept,
                    origins.Count + pending.Length, mappedFaces + pendingFaces > 0);
            while (done < pending.Length)
            {
                var step = Step(pending[done]);
                var kept = change == BrepHistoryChange.Kept;
                do
                {
                    var origin = pending[done++];
                    var mapped = MapOrigin(origin);
                    kept &= mapped.Kept;
                    if (IsFace(origin))
                        pendingFaces--;
                    foreach (var value in mapped.Origins)
                        if (origins.Add(value) && IsFace(value))
                            mappedFaces++;
                }
                while (done < pending.Length && Step(pending[done]) == step);
                change = ComposedChange(change, kept, origins.Count + pending.Length - done,
                    mappedFaces + pendingFaces > 0);
            }
            return new([..origins], change);
        }

        private BrepHistorySide MapSide(BrepHistorySide side)
        {
            var origins = side.Origins.SelectMany(origin => MapOrigin(origin).Origins).ToArray();
            return origins.Length == 0
                ? throw new InvalidOperationException("A meeting side lost all of its origins during substitution.")
                : new(origins);
        }

        internal BrepEdgeHistory MapEdge(BrepEdgeHistory edge)
        {
            var origins = new SortedSet<BrepHistoryEdgeOrigin>();
            foreach (var origin in edge.Origins)
                switch (origin)
                {
                    case BrepHistoryEdgeOrigin.Edge source when inner(source.OperandIndex) is { } replacement:
                        origins.UnionWith(InnerEdge(replacement.History, source.EdgeIndex).Origins.Select(value =>
                            value.MapOperand(index => checked(replacement.Offset + index))));
                        break;
                    case BrepHistoryEdgeOrigin.Meeting meeting:
                        origins.Add(new BrepHistoryEdgeOrigin.Meeting(MapSide(meeting.First), MapSide(meeting.Second)));
                        break;
                    default:
                        origins.Add(origin.MapOperand(outer));
                        break;
                }
            return edge with { Origins = [..origins] };
        }
    }

    /// <summary>Maps existing operands to a new list, where null drops an unreferenced operand.</summary>
    /// <param name="map">One target index per old operand. Several old operands may use the same target.</param>
    /// <param name="operandCount">The size of the new operand list.</param>
    /// <returns>The lineage with canonical, deduplicated origins.</returns>
    /// <exception cref="ArgumentException">The operand map has the wrong size or an invalid target index.</exception>
    /// <exception cref="InvalidOperationException">An origin refers to an operand removed by the map.</exception>
    public BrepHistory RenumberOperands(ReadOnlySpan<int?> map, int operandCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(operandCount);
        if (map.Length != OperandCount)
            throw new ArgumentException("The operand map has the wrong size.", nameof(map));
        foreach (var entry in map)
            if (entry is int index && (uint)index >= (uint)operandCount)
                throw new ArgumentException("The operand map contains an invalid target index.", nameof(map));
        var copy = map.ToArray();
        int Target(int index) => (uint)index < (uint)copy.Length && copy[index] is int target ? target
            : throw new InvalidOperationException("A history origin lies on a removed operand.");
        var faces = Faces.Select(face =>
        {
            ImmutableArray<BrepHistoryFaceOrigin> origins = [..face.Origins.Select(origin => origin.MapOperand(Target)).Distinct().Order()];
            return new BrepFaceHistory(origins, face.Change == BrepHistoryChange.Merged && origins.Length == 1
                ? BrepHistoryChange.Modified : face.Change);
        });
        var edges = Edges.Select(edge => edge with { Origins = [..edge.Origins.Select(origin => origin.MapOperand(Target)).Distinct().Order()] });
        return new(operandCount, [..faces], [..edges]);
    }

    /// <summary>Composes all operand histories over the same original operand list.</summary>
    /// <exception cref="ArgumentException">The operand histories have incompatible counts.</exception>
    /// <exception cref="InvalidOperationException">A lineage cannot be expressed through the given histories.</exception>
    public BrepHistory Compose(ReadOnlySpan<BrepHistory> operands)
    {
        if (operands.Length != OperandCount)
            throw new ArgumentException("The number of histories must equal the operand count.", nameof(operands));
        var common = operands.IsEmpty ? 0 : operands[0]?.OperandCount;
        foreach (var operand in operands)
            if (operand is null || operand.OperandCount != common)
                throw new ArgumentException("All operand histories must have the same original operand count.", nameof(operands));
        var result = SubstituteOperands(operands);
        var count = common.GetValueOrDefault();
        var map = new int?[result.OperandCount];
        for (var i = 0; i < map.Length; i++)
            map[i] = i % count;
        return result.RenumberOperands(map, count);
    }

    /// <summary>Marks kept and modified faces whose sole source also occurs in another result face.</summary>
    /// <returns>The history with shared splits in the same result order.</returns>
    public BrepHistory MarkSharedSplits()
    {
        var faces = Faces.ToBuilder();
        MarkSharedSplits(faces);
        return new(OperandCount, faces.MoveToImmutable(), Edges);
    }

    private static void MarkSharedSplits(ImmutableArray<BrepFaceHistory>.Builder faces)
    {
        var uses = new Dictionary<BrepHistoryFaceOrigin, int>();
        foreach (var face in faces)
            foreach (var origin in face.Origins)
                uses[origin] = uses.GetValueOrDefault(origin) + 1;
        for (var i = 0; i < faces.Count; i++)
        {
            var face = faces[i];
            if (face.Change is BrepHistoryChange.Kept or BrepHistoryChange.Modified &&
                face.Origins is [var origin] && uses[origin] > 1)
                faces[i] = face with { Change = BrepHistoryChange.Split };
        }
    }
}
