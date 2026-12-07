// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the typed origins and canonical meeting sides in solidcore-record/src/brep/history.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The source of a result face's geometry.</summary>
public enum BrepHistoryFaceOriginKind
{
    /// <summary>A face in a body operand.</summary>
    Face,
    /// <summary>A swept profile segment.</summary>
    Profile,
    /// <summary>The start or end cap of a sweep.</summary>
    Cap,
    /// <summary>A face created in place of an operand edge.</summary>
    Edge,
    /// <summary>A face offset from an operand face.</summary>
    Offset,
}

/// <summary>An exact face source in canonical operand and entity order.</summary>
public readonly record struct BrepHistoryFaceOrigin : IComparable<BrepHistoryFaceOrigin>
{
    private readonly int _operandIndex;

    private BrepHistoryFaceOrigin(BrepHistoryFaceOriginKind kind, int? operandIndex, int index)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        if (operandIndex is int operand)
            ArgumentOutOfRangeException.ThrowIfNegative(operand);
        Kind = kind;
        _operandIndex = operandIndex ?? 0;
        Index = index;
    }

    /// <summary>The type of source.</summary>
    public BrepHistoryFaceOriginKind Kind { get; }
    /// <summary>The source body operand, or null for a profile segment or sweep cap.</summary>
    public int? OperandIndex => Kind is BrepHistoryFaceOriginKind.Profile or BrepHistoryFaceOriginKind.Cap ? null : _operandIndex;
    /// <summary>The face, edge, or segment index. For caps, zero is the start and one is the end.</summary>
    public int Index { get; }

    /// <summary>Identifies a face in a body operand.</summary>
    public static BrepHistoryFaceOrigin Face(int operandIndex, int faceIndex) => new(BrepHistoryFaceOriginKind.Face, operandIndex, faceIndex);
    /// <summary>Identifies a swept segment in outer-bound then hole order.</summary>
    public static BrepHistoryFaceOrigin Profile(int segmentIndex) => new(BrepHistoryFaceOriginKind.Profile, null, segmentIndex);
    /// <summary>Identifies the start or end cap of a sweep.</summary>
    public static BrepHistoryFaceOrigin Cap(bool isEnd) => new(BrepHistoryFaceOriginKind.Cap, null, isEnd ? 1 : 0);
    /// <summary>Identifies an operand edge replaced by this face.</summary>
    public static BrepHistoryFaceOrigin Edge(int operandIndex, int edgeIndex) => new(BrepHistoryFaceOriginKind.Edge, operandIndex, edgeIndex);
    /// <summary>Identifies the operand face that was offset.</summary>
    public static BrepHistoryFaceOrigin Offset(int operandIndex, int faceIndex) => new(BrepHistoryFaceOriginKind.Offset, operandIndex, faceIndex);

    /// <inheritdoc />
    public int CompareTo(BrepHistoryFaceOrigin other) => (Kind, OperandIndex, Index).CompareTo((other.Kind, other.OperandIndex, other.Index));

    internal BrepHistoryFaceOrigin MapOperand(Func<int, int> map) => OperandIndex is int index
        ? new(Kind, map(index), Index) : this;
}

/// <summary>The sorted distinct source origins on one side of an intersection edge.</summary>
public sealed record BrepHistorySide : IComparable<BrepHistorySide>
{
    /// <summary>Creates a side from one or more face origins.</summary>
    /// <exception cref="ArgumentException">The origin sequence is empty.</exception>
    public BrepHistorySide(IEnumerable<BrepHistoryFaceOrigin> origins)
    {
        ArgumentNullException.ThrowIfNull(origins);
        Origins = [..origins.Distinct().Order()];
        if (Origins.IsEmpty)
            throw new ArgumentException("A meeting side requires at least one origin.", nameof(origins));
    }

    /// <summary>The canonical origins in this side.</summary>
    public ImmutableArray<BrepHistoryFaceOrigin> Origins { get; }

    /// <inheritdoc />
    public int CompareTo(BrepHistorySide? other) => other is null ? 1 : Origins.AsSpan().SequenceCompareTo(other.Origins.AsSpan());

    /// <inheritdoc />
    public bool Equals(BrepHistorySide? other) => other is not null && Origins.AsSpan().SequenceEqual(other.Origins.AsSpan());

    /// <inheritdoc />
    public override int GetHashCode()
    {
        var hash = new HashCode();
        foreach (var origin in Origins)
            hash.Add(origin);
        return hash.ToHashCode();
    }
}

/// <summary>The source of a result edge.</summary>
public abstract record BrepHistoryEdgeOrigin : IComparable<BrepHistoryEdgeOrigin>
{
    private BrepHistoryEdgeOrigin() { }

    /// <summary>An edge carried from a body operand.</summary>
    public sealed record Edge(int OperandIndex, int EdgeIndex) : BrepHistoryEdgeOrigin;

    /// <summary>An intersection of faces with origins on both sides.</summary>
    public sealed record Meeting : BrepHistoryEdgeOrigin
    {
        /// <summary>Creates a meeting, ordering the sides by their origins.</summary>
        public Meeting(BrepHistorySide first, BrepHistorySide second)
        {
            ArgumentNullException.ThrowIfNull(first);
            ArgumentNullException.ThrowIfNull(second);
            (First, Second) = first.CompareTo(second) <= 0 ? (first, second) : (second, first);
        }

        /// <summary>The lesser side in canonical order.</summary>
        public BrepHistorySide First { get; }
        /// <summary>The other side.</summary>
        public BrepHistorySide Second { get; }
    }

    /// <inheritdoc />
    public int CompareTo(BrepHistoryEdgeOrigin? other) => (this, other) switch
    {
        (_, null) => 1,
        (Edge a, Edge b) => (a.OperandIndex, a.EdgeIndex).CompareTo((b.OperandIndex, b.EdgeIndex)),
        (Edge, Meeting) => -1,
        (Meeting, Edge) => 1,
        (Meeting a, Meeting b) => a.First.CompareTo(b.First) is var order && order != 0 ? order : a.Second.CompareTo(b.Second),
        _ => throw new InvalidOperationException("The edge origin kind is invalid."),
    };

    internal BrepHistoryEdgeOrigin MapOperand(Func<int, int> map) => this switch
    {
        Edge edge => new Edge(map(edge.OperandIndex), edge.EdgeIndex),
        Meeting meeting => new Meeting(new(meeting.First.Origins.Select(origin => origin.MapOperand(map))),
            new(meeting.Second.Origins.Select(origin => origin.MapOperand(map)))),
        _ => throw new InvalidOperationException("The edge origin kind is invalid."),
    };
}
