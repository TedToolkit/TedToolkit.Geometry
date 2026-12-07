// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/prism.rs and solidcore/src/boolean/edge_history.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal readonly record struct PlanarBoundarySource(int Operand, int Region, int? Hole, int Segment, bool IsWhole);

internal sealed record PlanarRegionBoundaryHistory(PlanarProfileRegion Region, ImmutableArray<ImmutableArray<PlanarBoundarySource>?> Outer,
    ImmutableArray<ImmutableArray<ImmutableArray<PlanarBoundarySource>?>> Holes);

public static partial class PlanarProfileBoolean
{
    internal static ImmutableArray<PlanarRegionBoundaryHistory> CombineWithHistoryCore(ReadOnlySpan<PlanarProfileRegion> first,
        ReadOnlySpan<PlanarProfileRegion> second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken, long? maximumWork)
    {
        var history = new ProfileHistory();
        var geometry = CombineCore(first, second, operation, tolerance, cancellationToken, maximumWork, history);
        var identity = first.IsEmpty || second.IsEmpty;
        var operand = first.IsEmpty ? 1 : 0;
        var result = ImmutableArray.CreateBuilder<PlanarRegionBoundaryHistory>(geometry.Length);
        for (var i = 0; i < geometry.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = geometry[i];
            var outer = ReadLoop(region.Outer, i, null);
            var holeCount = region.Holes.IsDefault ? 0 : region.Holes.Length;
            var holes = ImmutableArray.CreateBuilder<ImmutableArray<ImmutableArray<PlanarBoundarySource>?>>(holeCount);
            for (var j = 0; j < holeCount; j++)
                holes.Add(ReadLoop(region.Holes[j], i, j));
            result.Add(new(region, outer, holes.MoveToImmutable()));
        }
        return result.MoveToImmutable();

        ImmutableArray<ImmutableArray<PlanarBoundarySource>?> ReadLoop(PlanarProfileLoop loop, int region, int? hole)
        {
            var entries = ImmutableArray.CreateBuilder<ImmutableArray<PlanarBoundarySource>?>(loop.Segments.Length);
            for (var segment = 0; segment < loop.Segments.Length; segment++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                entries.Add(identity ? history.Identity(new(operand, region, hole, segment, true)) : history.Read(loop.Segments[segment]));
            }
            return entries.MoveToImmutable();
        }
    }

    private sealed class ProfileHistory
    {
        // Evidence is optional and has its own allowance, like the native read-back observer.
        private int _remaining = 2_000_000;
        private readonly List<(PlanarBoundarySource Address, PlanarProfileSegment Original)> _inputs = [];
        private readonly Dictionary<PlanarProfileSegment, Evidence> _segments = new(ReferenceEqualityComparer.Instance);

        private readonly record struct Contribution(int Token, bool Whole);
        private sealed record Evidence(ImmutableArray<Contribution> Sources, bool EverySourceCoversSegment);

        internal PlanarProfileRegion[] Stamp(ReadOnlySpan<PlanarProfileRegion> regions, int operand)
        {
            var output = new PlanarProfileRegion[regions.Length];
            for (var i = 0; i < regions.Length; i++)
            {
                var region = regions[i];
                var outer = StampLoop(region.Outer, i, null);
                var holeCount = region.Holes.IsDefault ? 0 : region.Holes.Length;
                var holes = ImmutableArray.CreateBuilder<PlanarProfileLoop>(holeCount);
                for (var h = 0; h < holeCount; h++)
                    holes.Add(StampLoop(region.Holes[h], i, h));
                output[i] = new(outer, holes.MoveToImmutable());
            }
            return output;

            PlanarProfileLoop StampLoop(PlanarProfileLoop loop, int region, int? hole)
            {
                var copies = ImmutableArray.CreateBuilder<PlanarProfileSegment>(loop.Segments.Length);
                for (var i = 0; i < loop.Segments.Length; i++)
                {
                    var original = loop.Segments[i];
                    var copy = original;
                    if (Spend(4))
                    {
                        // A caller may supply the same immutable segment object at different input slots.
                        copy = original with { };
                        var token = _inputs.Count;
                        _inputs.Add((new(operand, region, hole, i, true), original));
                        _segments.Add(copy, new([new(token, true)], true));
                    }
                    copies.Add(copy);
                }
                return new(copies.MoveToImmutable());
            }
        }

        internal ImmutableArray<PlanarBoundarySource>? Identity(PlanarBoundarySource source) => Spend(1) ? [source] : null;

        internal ImmutableArray<PlanarBoundarySource>? Read(PlanarProfileSegment segment)
        {
            if (Find(segment) is not { } evidence || !Spend(evidence.Sources.Length))
                return null;
            return [.. evidence.Sources.Select(source => _inputs[source.Token].Address with { IsWhole = source.Whole })];
        }

        internal void Copy(PlanarProfileSegment original, PlanarProfileSegment copy)
        {
            if (Find(original) is { } evidence && PreservesArcPhase(original, copy))
                Store(copy, evidence);
        }

        internal void CopyPart(PlanarProfileSegment original, PlanarProfileSegment copy) => Store(copy, Slice(original, copy, 0, .5));

        internal void ObserveOverlap(ProfileArrangement.ProfileEdge first, ProfileArrangement.ProfileEdge second,
            ParameterInterval firstRange, ParameterInterval secondRange, bool sameDirection)
        {
            if (!Spend(4))
                return;
            (first.HistoryOverlaps ??= []).Add(new(second, firstRange, secondRange, sameDirection));
            (second.HistoryOverlaps ??= []).Add(new(first, secondRange, firstRange, sameDirection));
        }

        internal PlanarProfileSegment RecordFragment(ProfileArrangement.ProfileEdge edge, PlanarProfileSegment piece,
            PlanarProfileSegment directed, double start, double end)
        {
            if (!Spend(1))
                return directed;
            var evidence = Slice(edge.Segment, piece, start, end);
            if (evidence is not null && edge.HistoryOverlaps is { } overlaps)
                foreach (var overlap in overlaps)
                {
                    if (!Spend(1))
                        break;
                    if (overlap.Range.Max <= start || overlap.Range.Min >= end)
                        continue;
                    evidence = evidence.EverySourceCoversSegment &&
                        ReadCoincidentLine(edge.Segment, piece, overlap, start, end) is { EverySourceCoversSegment: true } other
                        ? Merge(evidence, other, joined: null)
                        : null;
                    if (evidence is null)
                        break;
                }

            // Do not mutate the evidence of an earlier source that the arrangement can still read.
            var selected = ReferenceEquals(edge.Segment, directed) ? directed with { } : directed;
            if (evidence is not null && (ReferenceEquals(piece, directed) || PreservesArcPhase(piece, directed)))
                Store(selected, evidence);
            return selected;
        }

        private static bool PreservesArcPhase(PlanarProfileSegment original, PlanarProfileSegment copy)
        {
            if (original is not ProfileArc a || copy is not ProfileArc b || a.StartAngleRadians == b.StartAngleRadians &&
                a.SweepRadians == b.SweepRadians)
                return true;
            // Argument reduction and reversal both round their angles. A very large authored phase can
            // lose the original traversal, even when the new representative shares its circle.
            var sweep = Math.Abs(a.SweepRadians);
            var scale = Math.Max(Math.Abs(a.StartAngleRadians), Math.Abs(b.StartAngleRadians)) + sweep;
            var limit = CertifiedGeometry.Gamma(128) * Math.Max(1, sweep);
            if (!(Math.Abs(b.SweepRadians) == sweep && CertifiedGeometry.Gamma(8) * scale <= limit))
                return false;
            var (sinA, cosA) = Math.SinCos(a.StartAngleRadians);
            var (sinB, cosB) = Math.SinCos(a.SweepRadians == b.SweepRadians ? b.StartAngleRadians : b.StartAngleRadians + b.SweepRadians);
            return double.Hypot(sinA - sinB, cosA - cosB) <= limit;
        }

        internal void JoinLines(ProfileLine first, ProfileLine second, ProfileLine joined)
        {
            if (Find(first) is not { } a || Find(second) is not { } b || first.End != second.Start ||
                !OnExactSupportingLine(first, second.End))
                return;
            // Strict order on one axis proves that the collinear pieces meet without retracing.
            var (start, middle, end) = first.Start.X != first.End.X
                ? (first.Start.X, first.End.X, second.End.X)
                : (first.Start.Y, first.End.Y, second.End.Y);
            if (!(start < middle && middle < end || end < middle && middle < start))
                return;
            Store(joined, Merge(a, b, joined));
        }

        private Evidence? ReadCoincidentLine(PlanarProfileSegment primary, PlanarProfileSegment piece,
            ProfileArrangement.ProfileOverlap overlap, double start, double end)
        {
            if (primary is not ProfileLine source || piece is not ProfileLine line || overlap.Other.Segment is not ProfileLine peer ||
                overlap.Range.Min > start || overlap.Range.Max < end ||
                !OnExactSupportingLine(source, peer.Start) || !OnExactSupportingLine(source, peer.End) ||
                !ContainsExactLinePiece(source, line) || !ContainsExactLinePiece(peer, line))
                return null;
            var a = Map(start);
            var b = Map(end);
            if (!(a >= overlap.OtherRange.Min && a <= overlap.OtherRange.Max && b >= overlap.OtherRange.Min &&
                  b <= overlap.OtherRange.Max && a != b))
                return null;
            var low = Math.Min(a, b);
            var high = Math.Max(a, b);
            var other = (ProfileLine)overlap.Other.Extract(low, high);
            // Tolerance-based overlap controls geometry. Only an exact paired run names both sources.
            if (line.Start != (a < b ? other.Start : other.End) || line.End != (a < b ? other.End : other.Start))
                return null;
            return Slice(peer, other, low, high);

            double Map(double value)
            {
                var fraction = (value - overlap.Range.Min) / overlap.Range.Length;
                return overlap.OtherRange.Evaluate(overlap.SameDirection ? fraction : 1 - fraction);
            }
        }

        private Evidence? Slice(PlanarProfileSegment segment, PlanarProfileSegment piece, double start, double end)
        {
            var source = Find(segment);
            if (source is null || start == 0 && end == 1)
                return source;
            // A later cut of a joined edge cannot inherit sources whose covered runs are unknown.
            if (!source.EverySourceCoversSegment || !Spend(source.Sources.Length))
                return null;
            if (piece is not ProfileLine line)
                return new([.. source.Sources.Select(contribution => contribution with { Whole = false })], true);

            if (segment is not ProfileLine current || !ContainsExactLinePiece(current, line))
                return null;
            var sources = ImmutableArray.CreateBuilder<Contribution>(source.Sources.Length);
            foreach (var contribution in source.Sources)
            {
                if (_inputs[contribution.Token].Original is not ProfileLine authored || !ContainsExactLinePiece(authored, line))
                    return null;
                sources.Add(contribution with { Whole = line.Start == authored.Start && line.End == authored.End ||
                    line.Start == authored.End && line.End == authored.Start });
            }
            return new(sources.MoveToImmutable(), true);
        }

        private static bool ContainsExactLinePiece(ProfileLine source, ProfileLine piece)
        {
            if (source.Start == source.End || piece.Start == piece.End ||
                !OnExactSupportingLine(source, piece.Start) || !OnExactSupportingLine(source, piece.End))
                return false;

            // For collinear points, the order on any nonconstant coordinate is the order on the line.
            if (source.Start.X != source.End.X)
                return Inside(source.Start.X, source.End.X, piece.Start.X, piece.End.X);
            return Inside(source.Start.Y, source.End.Y, piece.Start.Y, piece.End.Y);

            static bool Inside(double first, double last, double a, double b) =>
                Math.Min(first, last) <= Math.Min(a, b) && Math.Max(a, b) <= Math.Max(first, last);
        }

        private static bool OnExactSupportingLine(ProfileLine line, Point2d point)
        {
            if (point == line.Start || point == line.End)
                return true;
            var dx = ((RoundedInterval)line.End.X).TightSubtract(line.Start.X);
            var dy = ((RoundedInterval)line.End.Y).TightSubtract(line.Start.Y);
            var px = ((RoundedInterval)point.X).TightSubtract(line.Start.X);
            var py = ((RoundedInterval)point.Y).TightSubtract(line.Start.Y);
            var determinant = dx.TightMultiply(py).TightSubtract(dy.TightMultiply(px));
            if (determinant == default)
                return true;
            if (determinant.Low > 0 || determinant.High < 0)
                return false;

            // The homogeneous determinant uses the represented points directly. Rounded edge
            // differences can erase a small but nonzero orientation before an expansion sees it.
            return FloatingPointExpansion.TryDeterminant(new(line.Start.X, line.Start.Y, 1),
                new(line.End.X, line.End.Y, 1), new(point.X, point.Y, 1), out var expansion) &&
                FloatingPointExpansion.IsZero(expansion);
        }

        private Evidence? Merge(Evidence a, Evidence b, ProfileLine? joined)
        {
            if (!Spend(a.Sources.Length + b.Sources.Length))
                return null;
            var sources = ImmutableArray.CreateBuilder<Contribution>(a.Sources.Length + b.Sources.Length);
            var i = 0;
            var j = 0;
            var equalKeys = true;
            while (i < a.Sources.Length || j < b.Sources.Length)
            {
                if (j == b.Sources.Length || i < a.Sources.Length && a.Sources[i].Token < b.Sources[j].Token)
                {
                    sources.Add(a.Sources[i++]);
                    equalKeys = false;
                }
                else if (i == a.Sources.Length || b.Sources[j].Token < a.Sources[i].Token)
                {
                    sources.Add(b.Sources[j++]);
                    equalKeys = false;
                }
                else
                {
                    var first = a.Sources[i++];
                    var second = b.Sources[j++];
                    var whole = first.Whole || second.Whole;
                    if (!whole)
                    {
                        if (!a.EverySourceCoversSegment || !b.EverySourceCoversSegment)
                            return null;
                        if (joined is not null && _inputs[first.Token].Original is ProfileLine input)
                            whole = joined.Start == input.Start && joined.End == input.End || joined.Start == input.End && joined.End == input.Start;
                    }
                    sources.Add(first with { Whole = whole });
                }
            }
            return new(sources.ToImmutable(), a.EverySourceCoversSegment && b.EverySourceCoversSegment && (joined is null || equalKeys));
        }

        private Evidence? Find(PlanarProfileSegment segment) => Spend(1) ? _segments.GetValueOrDefault(segment) : null;

        private void Store(PlanarProfileSegment segment, Evidence? evidence)
        {
            if (evidence is not null && Spend(1) && !_segments.TryAdd(segment, evidence))
                _remaining = 0;
        }

        private bool Spend(int work)
        {
            if (work <= _remaining)
            {
                _remaining -= work;
                return true;
            }
            _remaining = 0;
            return false;
        }
    }
}
