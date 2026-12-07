// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/prism.rs::planar_regions_boolean_with_history.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <summary>Combines planar regions and reports the known original source of each output boundary segment.</summary>
    /// <param name="first">The first operand's regions in their original order.</param>
    /// <param name="second">The second operand's regions in their original order.</param>
    /// <param name="operation">Union, intersection, or subtraction of the second operand from the first.</param>
    /// <param name="tolerance">The planar reading tolerance, from 10⁻⁹ through 1 model units.</param>
    /// <param name="cancellationToken">Cancels boundary traversal and classification.</param>
    /// <param name="maximumWork">The optional nonnegative limit for the arrangement checkpoints used by <c>Boolean</c>.</param>
    /// <returns>The same regions as <c>Boolean</c>, each with source sets aligned to its boundary segments.</returns>
    /// <remarks>An entry is null when the complete source set cannot be proved, including through a tolerance-based join
    /// or when the independent source-tracking allowance is spent. The geometry still follows the same arrangement.</remarks>
    /// <inheritdoc cref="PlanarProfileBoolean.Combine" path="/exception"/>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="maximumWork"/> is negative.</exception>
    /// <exception cref="PlanarBooleanWorkLimitException">The operation reached its first checkpoint beyond the limit.</exception>
    public static ImmutableArray<PlanarProfileRegionWithHistoryRecord> BooleanWithHistory(ReadOnlySpan<PlanarProfileRegionRecord> first,
        ReadOnlySpan<PlanarProfileRegionRecord> second, PlanarBooleanOperation operation, double tolerance = 1e-7,
        CancellationToken cancellationToken = default, long? maximumWork = null)
    {
        var geometry = PlanarProfileBoolean.CombineWithHistoryCore(ReadRegions(first), ReadRegions(second), operation,
            tolerance, cancellationToken, maximumWork);
        var identity = first.IsEmpty || second.IsEmpty;
        var retained = operation == PlanarBooleanOperation.Union && first.IsEmpty ? second : first;
        var result = ImmutableArray.CreateBuilder<PlanarProfileRegionWithHistoryRecord>(geometry.Length);
        for (var i = 0; i < geometry.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var entry = geometry[i];
            var record = identity ? retained[i] : PlanarProfileConverter.ToRecord(entry.Region);
            result.Add(new(record, WriteLoop(entry.Outer), [.. entry.Holes.Select(WriteLoop)]));
        }
        cancellationToken.ThrowIfCancellationRequested();
        return result.MoveToImmutable();

        static ImmutableArray<ImmutableArray<PlanarProfileBoundarySourceRecord>?> WriteLoop(
            ImmutableArray<ImmutableArray<PlanarBoundarySource>?> loop) =>
            [.. loop.Select(sources => sources is { } known ? WriteSources(known) : (ImmutableArray<PlanarProfileBoundarySourceRecord>?)null)];

        static ImmutableArray<PlanarProfileBoundarySourceRecord> WriteSources(ImmutableArray<PlanarBoundarySource> sources) =>
            [.. sources.Select(source => new PlanarProfileBoundarySourceRecord(source.Operand, source.Region, source.Hole,
                source.Segment, source.IsWhole))];
    }
}
