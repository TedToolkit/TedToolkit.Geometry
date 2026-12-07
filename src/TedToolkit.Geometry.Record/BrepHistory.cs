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
        int Outer(int index) => index < operandIndex ? index : checked(index + delta);
        int Inner(int index) => checked(operandIndex + index);
        BrepFaceHistory InnerFace(int index) => (uint)index < (uint)inner.Faces.Length ? inner.Faces[index]
            : throw new InvalidOperationException("A face origin lies outside the substituted result.");
        BrepEdgeHistory InnerEdge(int index) => (uint)index < (uint)inner.Edges.Length ? inner.Edges[index]
            : throw new InvalidOperationException("An edge origin lies outside the substituted result.");

        (IEnumerable<BrepHistoryFaceOrigin> Origins, bool Kept) MapFace(BrepHistoryFaceOrigin origin)
        {
            if (origin.OperandIndex != operandIndex)
                return ([origin.MapOperand(Outer)], true);
            switch (origin.Kind)
            {
                case BrepHistoryFaceOriginKind.Face:
                    var face = InnerFace(origin.Index);
                    return (face.Origins.Select(origin => origin.MapOperand(Inner)), face.Change == BrepHistoryChange.Kept);
                case BrepHistoryFaceOriginKind.Offset:
                    var faces = InnerFace(origin.Index).Origins;
                    if (faces is [{ Kind: BrepHistoryFaceOriginKind.Face, OperandIndex: int operand } source])
                        return ([BrepHistoryFaceOrigin.Offset(Inner(operand), source.Index)], true);
                    throw new InvalidOperationException("An offset origin requires exactly one substituted source face.");
                case BrepHistoryFaceOriginKind.Edge:
                    if (InnerEdge(origin.Index).Origins is [BrepHistoryEdgeOrigin.Edge edge])
                        return ([BrepHistoryFaceOrigin.Edge(Inner(edge.OperandIndex), edge.EdgeIndex)], true);
                    throw new InvalidOperationException("A blend origin requires exactly one substituted source edge.");
                default:
                    throw new InvalidOperationException("Only body origins can refer to a substituted operand.");
            }
        }

        BrepHistorySide MapSide(BrepHistorySide side)
        {
            var origins = side.Origins.SelectMany(origin => MapFace(origin).Origins).ToArray();
            return origins.Length == 0
                ? throw new InvalidOperationException("A meeting side lost all of its origins during substitution.")
                : new(origins);
        }

        var faces = ImmutableArray.CreateBuilder<BrepFaceHistory>(Faces.Length);
        foreach (var face in Faces)
        {
            var origins = new SortedSet<BrepHistoryFaceOrigin>();
            var kept = face.Change == BrepHistoryChange.Kept;
            foreach (var origin in face.Origins)
            {
                var mapped = MapFace(origin);
                origins.UnionWith(mapped.Origins);
                kept &= mapped.Kept;
            }
            var change = face.Change == BrepHistoryChange.Generated || !origins.Any(origin => origin.Kind == BrepHistoryFaceOriginKind.Face)
                ? BrepHistoryChange.Generated : origins.Count > 1 ? BrepHistoryChange.Merged :
                kept ? BrepHistoryChange.Kept : BrepHistoryChange.Modified;
            faces.Add(new([..origins], change));
        }
        MarkSharedSplits(faces);

        var edges = ImmutableArray.CreateBuilder<BrepEdgeHistory>(Edges.Length);
        foreach (var edge in Edges)
        {
            var origins = new SortedSet<BrepHistoryEdgeOrigin>();
            foreach (var origin in edge.Origins)
                switch (origin)
                {
                    case BrepHistoryEdgeOrigin.Edge e when e.OperandIndex == operandIndex:
                        origins.UnionWith(InnerEdge(e.EdgeIndex).Origins.Select(origin => origin.MapOperand(Inner)));
                        break;
                    case BrepHistoryEdgeOrigin.Meeting meeting:
                        origins.Add(new BrepHistoryEdgeOrigin.Meeting(MapSide(meeting.First), MapSide(meeting.Second)));
                        break;
                    default:
                        origins.Add(origin.MapOperand(Outer));
                        break;
                }
            edges.Add(edge with { Origins = [..origins] });
        }
        return new(count, faces.MoveToImmutable(), edges.MoveToImmutable());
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
        var result = this;
        for (var i = operands.Length - 1; i >= 0; i--)
            result = result.SubstituteOperand(i, operands[i]);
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
