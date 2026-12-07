// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/prism.rs with an exact-segment 2D boundary arrangement.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Represents a planar Boolean operation that attempted more work than its caller allowed.</summary>
public sealed class PlanarBooleanWorkLimitException : InvalidOperationException
{
    internal PlanarBooleanWorkLimitException(long limit, ulong spent)
        : base(FormattableString.Invariant($"The planar Boolean attempted {spent} work units with a limit of {limit}."))
    {
        Limit = limit;
        Spent = spent;
    }

    /// <summary>Gets the caller's nonnegative work limit.</summary>
    public long Limit { get; }

    /// <summary>Gets the number of work units reached, including the first unit that was refused.</summary>
    public ulong Spent { get; }
}

/// <summary>Combines planar material while retaining bounded pieces of the operand curves.</summary>
public static partial class PlanarProfileBoolean
{
    private const double ExtrusionTolerance = 1e-7;

    /// <summary>Computes a planar union, intersection, or difference of two collections of regions.</summary>
    /// <param name="first">The first operand's material regions. Each hole belongs to its own region.</param>
    /// <param name="second">The second operand's material regions.</param>
    /// <param name="operation">The material operation. Difference removes the second operand from the first.</param>
    /// <param name="tolerance">The planar reading tolerance in model units, from 10⁻⁹ through 1.</param>
    /// <param name="cancellationToken">Cancels boundary traversal and classification.</param>
    /// <returns>The resulting regions, or an empty array when no material remains.</returns>
    /// <exception cref="ArgumentException">A profile is outside the supported construction bounds.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The operation or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A boundary or material classification cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static ImmutableArray<PlanarProfileRegion> Combine(ReadOnlySpan<PlanarProfileRegion> first,
        ReadOnlySpan<PlanarProfileRegion> second, PlanarBooleanOperation operation, double tolerance = ExtrusionTolerance,
        CancellationToken cancellationToken = default) => CombineCore(first, second, operation, tolerance, cancellationToken, maximumWork: null);

    internal static ImmutableArray<PlanarProfileRegion> CombineCore(ReadOnlySpan<PlanarProfileRegion> first,
        ReadOnlySpan<PlanarProfileRegion> second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken, long? maximumWork) =>
        CombineCore(first, second, operation, tolerance, cancellationToken, maximumWork, history: null);

    private static ImmutableArray<PlanarProfileRegion> CombineCore(ReadOnlySpan<PlanarProfileRegion> first,
        ReadOnlySpan<PlanarProfileRegion> second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken, long? maximumWork, ProfileHistory? history)
    {
        if (operation is not (PlanarBooleanOperation.Union or PlanarBooleanOperation.Intersection or PlanarBooleanOperation.Difference))
            throw new ArgumentOutOfRangeException(nameof(operation));
        if (maximumWork is < 0)
            throw new ArgumentOutOfRangeException(nameof(maximumWork));
        var arrangement = new ProfileArrangement(tolerance, cancellationToken, maximumWork, history);
        CheckProfiles([.. first, .. second], tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        if (first.IsEmpty || second.IsEmpty)
            return operation switch
            {
                PlanarBooleanOperation.Union => first.IsEmpty ? [.. second] : [.. first],
                PlanarBooleanOperation.Difference => [.. first],
                _ => [],
            };
        var a = arrangement.Normalize(history is null ? first : history.Stamp(first, operand: 0));
        var b = arrangement.Normalize(history is null ? second : history.Stamp(second, operand: 1));
        var result = Brep.OrderPlanarProfiles(arrangement.Combine(a, b, operation), tolerance,
            history is null ? null : history.Copy);
        cancellationToken.ThrowIfCancellationRequested();
        return result;
    }

    internal static ImmutableArray<PlanarProfileRegion> NormalizeForExtrusion(ReadOnlySpan<PlanarProfileRegion> regions,
        CancellationToken cancellationToken)
    {
        if (regions.IsEmpty)
            throw new ArgumentException("Extrusion requires at least one planar region.", nameof(regions));
        var arrangement = new ProfileArrangement(ExtrusionTolerance, cancellationToken);
        CheckProfiles(regions, ExtrusionTolerance);
        var normalized = arrangement.Normalize(regions);
        if (normalized.IsEmpty)
            throw new NotSupportedException("No planar material remains to extrude.");
        arrangement.CheckSeparatedRegions(normalized);
        return Brep.OrderPlanarProfiles(normalized, ExtrusionTolerance);
    }

    private static void CheckProfiles(ReadOnlySpan<PlanarProfileRegion> regions, double tolerance)
    {
        if (PlanarProfileTopology.GetRefusal(regions, tolerance, Brep.DefaultTolerance) is { } refusal)
            throw new ArgumentException($"The planar topology profile was refused ({refusal}).", nameof(regions));
    }

    private sealed partial class ProfileArrangement
    {
        private readonly double _join;
        private readonly double _contact;
        private readonly double _tolerance;
        private readonly CancellationToken _cancellation;
        private readonly long? _maximumWork;
        private readonly ProfileHistory? _history;
        private ulong _spent;

        internal ProfileArrangement(double tolerance, CancellationToken cancellationToken, long? maximumWork = null,
            ProfileHistory? history = null)
        {
            if (!(tolerance is >= 1e-9 and <= 1))
                throw new ArgumentOutOfRangeException(nameof(tolerance));
            cancellationToken.ThrowIfCancellationRequested();
            _tolerance = tolerance;
            _join = 10 * tolerance;
            _contact = Math.Min(1e-8, tolerance * .1);
            _cancellation = cancellationToken;
            _maximumWork = maximumWork;
            _history = history;
        }

        private void CheckWork()
        {
            _cancellation.ThrowIfCancellationRequested();
            if (_maximumWork is long limit && ++_spent > (ulong)limit)
                throw new PlanarBooleanWorkLimitException(limit, _spent);
        }

        internal ImmutableArray<PlanarProfileRegion> Normalize(ReadOnlySpan<PlanarProfileRegion> regions)
        {
            var operands = new List<ImmutableArray<PlanarProfileRegion>>();
            foreach (var region in regions)
            {
                CheckWork();
                var (material, holes) = PlanarProfileTopology.PrepareLoops(region, _tolerance,
                    _history is null ? null : _history.Copy);
                var positive = Unite(material.Select(AsOperand).ToList());
                if (positive.IsEmpty)
                    continue;
                var negative = Unite(holes.Select(AsOperand).ToList());
                var retained = Combine(positive, negative, PlanarBooleanOperation.Difference);
                if (retained.IsEmpty)
                    throw new NotSupportedException("The holes take all the material of a region.");
                operands.Add(retained);
            }
            return Unite(operands);
        }

        private ImmutableArray<PlanarProfileRegion> Unite(List<ImmutableArray<PlanarProfileRegion>> operands)
        {
            while (operands.Count > 1)
            {
                var next = new List<ImmutableArray<PlanarProfileRegion>>((operands.Count + 1) / 2);
                for (var i = 0; i < operands.Count; i += 2)
                    next.Add(i + 1 == operands.Count ? operands[i] : Combine(operands[i], operands[i + 1], PlanarBooleanOperation.Union));
                operands = next;
            }
            return operands.Count == 0 ? [] : operands[0];
        }

        private ImmutableArray<PlanarProfileRegion> AsOperand(PlanarProfileLoop loop) =>
            [new(new([.. loop.Segments.SelectMany(BuildPieces)]), [])];

        private IEnumerable<PlanarProfileSegment> BuildPieces(PlanarProfileSegment segment)
        {
            if (segment is not ProfileArc arc)
            {
                yield return segment;
                yield break;
            }
            if (!PlanarProfileTopology.TryGetBuildSweep(arc, Brep.DefaultTolerance, out var sweep))
                throw new ArgumentException("The arc is outside the supported construction bounds.");
            if (Math.Abs(sweep) == Math.Tau)
            {
                var half = sweep * .5;
                var first = arc with { SweepRadians = half };
                var second = arc with { StartAngleRadians = arc.StartAngleRadians + half, SweepRadians = half };
                if (sweep == arc.SweepRadians)
                {
                    _history?.CopyPart(arc, first);
                    _history?.CopyPart(arc, second);
                }
                yield return first;
                yield return second;
            }
            else
                yield return arc;
        }

        internal ImmutableArray<PlanarProfileRegion> Combine(ImmutableArray<PlanarProfileRegion> first,
            ImmutableArray<PlanarProfileRegion> second, PlanarBooleanOperation operation)
        {
            CheckWork();
            if (first.IsEmpty || second.IsEmpty)
                return operation switch
                {
                    PlanarBooleanOperation.Union => first.IsEmpty ? second : first,
                    PlanarBooleanOperation.Difference => first,
                    _ => [],
                };
            var a = new Operand(first);
            var b = new Operand(second);
            FindContacts(a.Edges, b.Edges);

            var kept = new List<PlanarProfileSegment>();
            Select(a, b, fromFirst: true, kept);
            Select(b, a, fromFirst: false, kept);
            return PlanarProfileRegion.GroupOrientedLoops([.. Assemble(kept)], requireDecidedContainment: true);

            void Select(Operand source, Operand other, bool fromFirst, List<PlanarProfileSegment> selected)
            {
                foreach (var edge in source.Edges)
                {
                    CheckWork();
                    foreach (var (start, end) in edge.Intervals(_contact))
                    {
                        CheckWork();
                        var middle = double.Lerp(start, end, .5);
                        var point = edge.Segment.Evaluate(middle);
                        var (otherLeft, otherRight) = (false, false);
                        if (edge.GetOverlappingSide(middle) is { } otherOnLeft)
                        {
                            if (!fromFirst)
                                continue;
                            (otherLeft, otherRight) = (otherOnLeft, !otherOnLeft);
                        }
                        else
                            (otherLeft, otherRight) = other.Contains(point) is { } inside
                                ? (inside, inside) : ReadSides(edge, other, start, middle, end);
                        var left = fromFirst ? Keep(true, otherLeft) : Keep(otherLeft, true);
                        var right = fromFirst ? Keep(false, otherRight) : Keep(otherRight, false);
                        if (left == right)
                            continue;
                        var segment = edge.Extract(start, end);
                        var directed = left ? segment : segment.Reverse();
                        selected.Add(_history is null ? directed : _history.RecordFragment(edge, segment, directed, start, end));
                    }
                }
            }

            bool Keep(bool inFirst, bool inSecond) => operation switch
            {
                PlanarBooleanOperation.Union => inFirst || inSecond,
                PlanarBooleanOperation.Intersection => inFirst && inSecond,
                _ => inFirst && !inSecond,
            };
        }

        private (bool Left, bool Right) ReadSides(ProfileEdge edge, Operand other, double start, double middle, double end)
        {
            var p = edge.Segment.Evaluate(middle);
            var tangent = edge.Segment.Evaluate(double.Lerp(middle, end, .0001))
                .OffsetFrom(edge.Segment.Evaluate(double.Lerp(middle, start, .0001)));
            var length = tangent.Length;
            if (!(length > 0))
                throw new NotSupportedException("A planar Boolean boundary has an unresolved tangent.");
            var normal = new Vector2d(-tangent.Y / length, tangent.X / length);
            var extent = Math.Min(p.DistanceTo(edge.Segment.Evaluate(start)), p.DistanceTo(edge.Segment.Evaluate(end)));
            // The offset resolves a boundary probe only within the local split interval.
            var step = Math.Min(extent * .01, Math.Max(_contact * 4, 128 * CertifiedGeometry.Gamma(2) * edge.Bounds.MaximumMagnitude));
            for (var i = 0; i < 4 && step > 0; i++, step *= .5)
                if (other.Contains(p.Along(normal, step)) is { } left && other.Contains(p.Along(normal, -step)) is { } right)
                    return (left, right);
            throw new NotSupportedException("The sides of a planar Boolean boundary could not be classified.");
        }

        private sealed class Operand
        {
            private readonly (PlanarProfileRegion Region, Bounds2d Bounds)[] _regions;
            internal ProfileEdge[] Edges { get; }

            internal Operand(ImmutableArray<PlanarProfileRegion> regions)
            {
                var edges = new List<ProfileEdge>();
                _regions = new (PlanarProfileRegion, Bounds2d)[regions.Length];
                for (var i = 0; i < regions.Length; i++)
                {
                    var region = regions[i];
                    var outer = region.Outer.Segments.Select(segment => new ProfileEdge(segment)).ToArray();
                    var bounds = Bounds2d.Empty;
                    foreach (var edge in outer)
                        bounds = bounds.Include(edge.Bounds.Min).Include(edge.Bounds.Max);
                    _regions[i] = (region, bounds);
                    edges.AddRange(outer);
                    foreach (var hole in region.Holes)
                        edges.AddRange(hole.Segments.Select(segment => new ProfileEdge(segment)));
                }
                Edges = [.. edges];
            }

            internal bool? Contains(Point2d point)
            {
                var decided = true;
                foreach (var (region, bounds) in _regions)
                {
                    if (point.X < bounds.Min.X || point.X > bounds.Max.X || point.Y < bounds.Min.Y || point.Y > bounds.Max.Y)
                        continue;
                    var outer = region.Outer.Contains(point);
                    if (outer == false)
                        continue;
                    var uncertain = outer is null;
                    var inHole = false;
                    foreach (var hole in region.Holes)
                    {
                        var contains = hole.Contains(point);
                        if (contains == true)
                        {
                            inHole = true;
                            break;
                        }
                        uncertain |= contains is null;
                    }
                    if (!inHole && !uncertain)
                        return true;
                    decided &= inHole || !uncertain;
                }
                return decided ? false : null;
            }
        }
    }
}
