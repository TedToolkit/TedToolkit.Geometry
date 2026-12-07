// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts match_loft_sections in solidcore-ops/src/sweep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Builds an uncapped portable loft through two planar sections with one tangent end.</summary>
    /// <param name="first">The section at the beginning of the loft.</param>
    /// <param name="last">The section at the end of the loft.</param>
    /// <param name="tangentEnd">The rim where the tangent follows the connector between the section centers.</param>
    /// <param name="crown">The derivative adjustment, from −0.9 to 3.</param>
    /// <param name="faced">Whether to orient the sheet outward from the region between the sections.</param>
    /// <param name="modelTolerance">The finite positive distance for matching and sewing.</param>
    /// <param name="cancellationToken">Cancels conversion and construction.</param>
    /// <returns>The portable sheet and its source segment mapping in face order.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreatePlanarTangentLoftSheet" path="/exception"/>
    public static LoftSheetRecordResult LoftSheetPlanarG1(PlanarLoftSectionRecord first, PlanarLoftSectionRecord last,
        CurveEnd tangentEnd, double crown = 0, bool faced = true, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(last);
        cancellationToken.ThrowIfCancellationRequested();
        var a = new PlanarLoftSection(FrameConverter.ToKernel(first.Plane), PlanarProfileConverter.ToKernel(first.Loop));
        var b = new PlanarLoftSection(FrameConverter.ToKernel(last.Plane), PlanarProfileConverter.ToKernel(last.Loop));
        var result = BrepPrimitives.CreatePlanarTangentLoftSheet(a, b, tangentEnd, crown, faced, modelTolerance, cancellationToken);
        return new(BrepConverter.ToRecord(result.Body), result.FaceSources);
    }

    /// <summary>Matches portable loft sections that include at most one noncircular reference loop.</summary>
    /// <param name="sections">The closed profiles in loft order in their own sketch planes.</param>
    /// <param name="maxSegments">The maximum allowed segment count per output section.</param>
    /// <param name="cancellationToken">Cancels the match.</param>
    /// <returns>The matched profiles and original segment mapping, or null when the segment limit is exceeded.</returns>
    /// <exception cref="ArgumentException">An input plane or loop is invalid, or the geometry requires noncircular section matching.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static ImmutableArray<MatchedLoftSectionRecord>? MatchCircularLoftSections(ReadOnlySpan<PlanarLoftSectionRecord> sections,
        int maxSegments, CancellationToken cancellationToken = default) =>
        MatchLoftSectionRecords(sections, maxSegments, circularOnly: true, cancellationToken);

    /// <summary>Matches portable closed loft sections to a common sequence of vertices.</summary>
    /// <param name="sections">The sections in loft order, with each profile expressed in its own plane.</param>
    /// <param name="maxSegments">The maximum segment count for each matched section.</param>
    /// <param name="cancellationToken">Cancels the match.</param>
    /// <returns>The matched profiles and their original segment indices, or <see langword="null"/> when the match exceeds its limits.</returns>
    /// <exception cref="ArgumentException">An input plane, profile, or segment limit is invalid.</exception>
    /// <exception cref="ArithmeticException">An ordered correspondence or a required cut cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static ImmutableArray<MatchedLoftSectionRecord>? MatchLoftSections(ReadOnlySpan<PlanarLoftSectionRecord> sections,
        int maxSegments, CancellationToken cancellationToken = default) =>
        MatchLoftSectionRecords(sections, maxSegments, circularOnly: false, cancellationToken);

    /// <summary>Matches portable closed sections while retaining subdivisions of the same drawn curve.</summary>
    /// <param name="sections">The closed section profiles with their authored continuation flags.</param>
    /// <param name="maxSegments">The maximum segment count for each matched section.</param>
    /// <param name="cancellationToken">Cancels conversion and section matching.</param>
    /// <returns>The matched profiles and shared continuation flags, or null when the match exceeds its limits.</returns>
    /// <seealso cref="LoftSectionMatching.MatchRuns"/>
    public static ImmutableArray<MatchedLoftRunSectionRecord>? MatchLoftSectionRuns(ReadOnlySpan<PlanarLoftRunSectionRecord> sections,
        int maxSegments, CancellationToken cancellationToken = default)
    {
        var shapes = new PlanarLoftRunSection[sections.Length];
        for (var i = 0; i < shapes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var item = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            ArgumentNullException.ThrowIfNull(item.Section);
            var profile = new PlanarLoftSection(FrameConverter.ToKernel(item.Section.Plane), PlanarProfileConverter.ToKernel(item.Section.Loop));
            shapes[i] = new(profile, item.ContinuesPrevious);
        }
        return LoftSectionMatching.MatchRuns(shapes, maxSegments, cancellationToken) is { } matched
            ? [.. matched.Select(section => new MatchedLoftRunSectionRecord(PlanarProfileConverter.ToRecord(section.Loop),
                section.SourceSegments, section.ContinuesPrevious))]
            : null;
    }

    private static ImmutableArray<MatchedLoftSectionRecord>? MatchLoftSectionRecords(ReadOnlySpan<PlanarLoftSectionRecord> sections,
        int maxSegments, bool circularOnly, CancellationToken cancellationToken)
    {
        var shapes = new PlanarLoftSection[sections.Length];
        for (var i = 0; i < shapes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i];
            ArgumentNullException.ThrowIfNull(section);
            shapes[i] = new(FrameConverter.ToKernel(section.Plane), PlanarProfileConverter.ToKernel(section.Loop));
        }
        var matched = circularOnly ? LoftSectionMatching.MatchCircular(shapes, maxSegments, cancellationToken) :
            LoftSectionMatching.Match(shapes, maxSegments, cancellationToken);
        return matched is { } result
            ? [.. result.Select(section => new MatchedLoftSectionRecord(PlanarProfileConverter.ToRecord(section.Loop), section.SourceSegments))]
            : null;
    }
}
