// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Imprint in solidcore-ops/src/boolean.rs and coincident boundary
// insertion in boolean/topology_intersector/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Inserts the tool's boundary intersections into this body without removing material.</summary>
    /// <param name="tool">The body supplying the intersection geometry.</param>
    /// <param name="tolerance">The optional finite positive model tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection and topology reconstruction.</param>
    /// <returns>The snapshot with the inserted vertices and face sections.</returns>
    /// <exception cref="ArgumentNullException">The tool is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A contact requires an unsupported topology edit.</exception>
    public Brep Imprint(Brep tool, double? tolerance = null, CancellationToken cancellationToken = default) =>
        ImprintSections(tool, tolerance, cancellationToken, trackProvenance: false).Body;

    internal ProtoFaceSectionImprint ImprintSections(Brep tool, double? tolerance, CancellationToken cancellationToken,
        bool trackProvenance)
    {
        var sections = FindImprintSections(tool, tolerance, cancellationToken);
        return sections.Topology.ImprintFaceSections(sections.First, sections.Edges.AsSpan(), cancellationToken, trackProvenance);
    }

    /// <summary>Imprints both operands and reports corresponding section edges and contact vertices in the resulting snapshots.</summary>
    /// <param name="tool">The other operand.</param>
    /// <param name="tolerance">The optional finite positive model tolerance.</param>
    /// <param name="cancellationToken">Cancels the intersection or topology reconstruction.</param>
    /// <returns>The two imprinted snapshots and their common entities, ordered by their first-operand indices.</returns>
    /// <exception cref="BrepImprintConflictException">An entity is related to two distinct counterparts.</exception>
    public BrepImprintPair ImprintBoth(Brep tool, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var sections = FindImprintSections(tool, tolerance, cancellationToken);
        var (first, second) = sections.Topology.ImprintFaceSections(sections.First, sections.Second,
            sections.Edges.AsSpan(), cancellationToken);
        return BrepImprintPair.FromSections(first, second, cancellationToken);
    }

    private ProtoBodyFaceIntersections FindImprintSections(Brep tool, double? tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(tool);
        if (tolerance is { } value && (!(value > 0) || !double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var (stock, cutter) = MatchBooleanOperandTolerances(this, tool, cancellationToken);
        var zone = tolerance ?? Math.Max(DefaultTolerance, Math.Max(stock.Tolerance, cutter.Tolerance));
        return ProtoTopologyManager.IntersectBodyFaces(stock, cutter, zone, cancellationToken);
    }
}
