// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable loft section interface in solidcore-ops/src/sweep.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A loft section expressed as a sketch plane and an ordered profile loop.</summary>
public sealed record PlanarLoftSectionRecord(SketchPlaneRecord Plane, PlanarProfileLoopRecord Loop);

/// <summary>A matched profile and its original segment indices in matching order.</summary>
public sealed record MatchedLoftSectionRecord(PlanarProfileLoopRecord Loop, ImmutableArray<ImmutableArray<int>> SourceSegments);

/// <summary>A closed planar loft section with its original curve continuation flags.</summary>
/// <param name="Section">The portable profile and plane.</param>
/// <param name="ContinuesPrevious">Whether each segment comes from the same drawn curve as the previous segment.
/// The first flag refers to the last segment, and a missing flag is false.</param>
public sealed record PlanarLoftRunSectionRecord(PlanarLoftSectionRecord Section, ImmutableArray<bool> ContinuesPrevious = default);

/// <summary>A matched portable profile with original segment mapping and shared run continuation flags.</summary>
/// <param name="Loop">The portable matched profile in its section plane.</param>
/// <param name="SourceSegments">The original authored indices represented by each segment.</param>
/// <param name="ContinuesPrevious">The shared continuation flags in segment order. The first is false.</param>
public sealed record MatchedLoftRunSectionRecord(PlanarProfileLoopRecord Loop, ImmutableArray<ImmutableArray<int>> SourceSegments,
    ImmutableArray<bool> ContinuesPrevious);
