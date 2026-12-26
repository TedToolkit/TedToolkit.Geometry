// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Source witnesses: cad-values/src/history.rs, substitute_all tests.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using Change = TedToolkit.Geometry.Record.BrepHistoryChange;
using FaceOrigin = TedToolkit.Geometry.Record.BrepHistoryFaceOrigin;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BrepHistoryAllOperandsTests
{
    [Test]
    public async Task Should_concatenate_operand_lists_and_retain_the_same_change_as_each_substitution()
    {
        var identity = new BrepHistory(1, [Face(Change.Kept, FaceOrigin.Face(0, 0))], []);
        var twice = new BrepHistory(2,
            [Face(Change.Kept, FaceOrigin.Face(1, 0)), Face(Change.Kept, FaceOrigin.Face(1, 0))], []);
        var outer = new BrepHistory(2,
            [Face(Change.Kept, FaceOrigin.Face(1, 0), FaceOrigin.Face(1, 1)),
             Face(Change.Kept, FaceOrigin.Face(0, 0))], []);

        var composed = outer.SubstituteOperands([identity, twice]);
        await Assert.That(composed.OperandCount).IsEqualTo(3);
        await Assert.That(composed.Faces[0].Origins.Single()).IsEqualTo(FaceOrigin.Face(2, 0));
        await Assert.That(composed.Faces[0].Change).IsEqualTo(Change.Kept);
        await Assert.That(composed.Faces[1].Origins.Single()).IsEqualTo(FaceOrigin.Face(0, 0));
        await Assert.That(Same(composed, Sequential(outer, [identity, twice]))).IsTrue();

        await Assert.That(() => outer.SubstituteOperands([identity])).Throws<ArgumentException>();
        await Assert.That(outer.OperandCount).IsEqualTo(2);
        var alone = new BrepHistory(0, [Face(Change.Kept, FaceOrigin.Cap(true), FaceOrigin.Cap(true))], []);
        await Assert.That(ReferenceEquals(alone, alone.SubstituteOperands([]))).IsTrue();
    }

    [Test]
    public async Task Should_preserve_all_whole_source_edges_of_a_blend_and_refuse_generated_edges()
    {
        var outer = new BrepHistory(1, [Face(Change.Generated, FaceOrigin.Edge(0, 0))],
            [new([0], [Source(0, 0)])]);
        var inner = new BrepHistory(2, [], [new([], [Source(0, 4), Source(1, 6), Source(1, 6)])]);
        var result = outer.SubstituteOperands([inner]);
        await Assert.That(result.Faces[0].Origins.AsSpan().SequenceEqual(
            new[] { FaceOrigin.Edge(0, 4), FaceOrigin.Edge(1, 6) })).IsTrue();
        await Assert.That(Same(result, outer.SubstituteOperand(0, inner))).IsTrue();
        await Assert.That(result.Edges[0].Origins.Length).IsEqualTo(2);
        var generated = new BrepHistory(2, [], [new([], [Source(0, 4),
            new BrepHistoryEdgeOrigin.Meeting(new([FaceOrigin.Face(0, 0)]), new([FaceOrigin.Face(1, 0)]))])]);
        await Assert.That(() => outer.SubstituteOperands([generated])).Throws<InvalidOperationException>();
        await Assert.That(() => outer.SubstituteOperand(0, generated)).Throws<InvalidOperationException>();
        await Assert.That(outer.Faces[0].Origins.Single()).IsEqualTo(FaceOrigin.Edge(0, 0));
    }

    [Test]
    public async Task Should_match_last_to_first_substitution_across_generated_merged_and_shared_histories()
    {
        var random = new Random(0x288650);
        var passed = 0;
        var refused = 0;
        for (var run = 0; run < 2000; run++)
        {
            var inners = new BrepHistory[random.Next(5)];
            for (var i = 0; i < inners.Length; i++)
            {
                var counts = Enumerable.Range(0, random.Next(3))
                    .Select(_ => new BrepHistoryCounts(random.Next(1, 5), random.Next(1, 5))).ToArray();
                inners[i] = RandomHistory(random, counts, random.Next(5), random.Next(5));
            }
            var innerCounts = inners.Select(inner => new BrepHistoryCounts(inner.Faces.Length, inner.Edges.Length)).ToArray();
            var outer = RandomHistory(random, innerCounts, random.Next(7), random.Next(5));
            var expected = TryCompose(() => Sequential(outer, inners));
            var actual = TryCompose(() => outer.SubstituteOperands(inners));
            if (expected is null || actual is null)
            {
                if (expected is not null || actual is not null)
                    throw new InvalidOperationException($"Composition refusal differs at run {run}.");
                refused++;
            }
            else
            {
                if (!Same(expected, actual))
                    throw new InvalidOperationException($"Composition result differs at run {run}.");
                passed++;
            }
        }
        await Assert.That(passed).IsGreaterThan(200);
        await Assert.That(refused).IsGreaterThan(200);
    }

    private static BrepHistory? TryCompose(Func<BrepHistory> composition)
    {
        try
        {
            return composition();
        }
        catch (InvalidOperationException)
        {
            return null;
        }
    }

    private static BrepHistory Sequential(BrepHistory outer, ReadOnlySpan<BrepHistory> inners)
    {
        for (var i = inners.Length - 1; i >= 0; i--)
            outer = outer.SubstituteOperand(i, inners[i]);
        return outer;
    }

    private static bool Same(BrepHistory a, BrepHistory b) =>
        a.OperandCount == b.OperandCount && a.Faces.Length == b.Faces.Length && a.Edges.Length == b.Edges.Length &&
        a.Faces.Zip(b.Faces).All(pair => pair.First.Change == pair.Second.Change &&
            pair.First.Origins.AsSpan().SequenceEqual(pair.Second.Origins.AsSpan())) &&
        a.Edges.Zip(b.Edges).All(pair => pair.First.Faces.AsSpan().SequenceEqual(pair.Second.Faces.AsSpan()) &&
            pair.First.Origins.AsSpan().SequenceEqual(pair.Second.Origins.AsSpan()));

    private static BrepFaceHistory Face(Change change, params FaceOrigin[] origins) => new([..origins], change);
    private static BrepHistoryEdgeOrigin.Edge Source(int operand, int edge) => new(operand, edge);

    private static BrepHistory RandomHistory(Random random, BrepHistoryCounts[] counts, int faceCount, int edgeCount)
    {
        int Operand() => random.Next(counts.Length + 1);
        int Index(int operand, bool edge) => random.Next(1 + (operand < counts.Length
            ? edge ? counts[operand].Edges : counts[operand].Faces : 2));
        FaceOrigin Origin()
        {
            var operand = Operand();
            return random.Next(5) switch
            {
                0 => FaceOrigin.Face(operand, Index(operand, false)),
                1 => FaceOrigin.Edge(operand, Index(operand, true)),
                2 => FaceOrigin.Offset(operand, Index(operand, false)),
                3 => FaceOrigin.Cap(random.Next(2) == 1),
                _ => FaceOrigin.Profile(random.Next(3)),
            };
        }
        BrepHistorySide Side() => new(Enumerable.Range(0, random.Next(1, 4)).Select(_ => Origin()));
        BrepHistoryEdgeOrigin EdgeOrigin()
        {
            if (random.Next(2) == 0)
            {
                var operand = Operand();
                return Source(operand, Index(operand, true));
            }
            return new BrepHistoryEdgeOrigin.Meeting(Side(), Side());
        }

        var faces = ImmutableArray.CreateBuilder<BrepFaceHistory>(faceCount);
        for (var i = 0; i < faceCount; i++)
        {
            var origins = Enumerable.Range(0, random.Next(4)).Select(_ => Origin()).ToArray();
            faces.Add(Face((Change)random.Next(5), origins));
        }
        var edges = ImmutableArray.CreateBuilder<BrepEdgeHistory>(edgeCount);
        for (var i = 0; i < edgeCount; i++)
        {
            var incident = faceCount == 0 ? ImmutableArray<int>.Empty : [random.Next(faceCount), random.Next(faceCount)];
            var origins = Enumerable.Range(0, random.Next(3)).Select(_ => EdgeOrigin());
            edges.Add(new(incident, [..origins]));
        }
        return new(counts.Length, faces.MoveToImmutable(), edges.MoveToImmutable());
    }
}
