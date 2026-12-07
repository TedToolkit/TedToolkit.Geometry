// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the transient boundary history in solidcore-record/src/profile.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Identifies an original input segment that supplied an output boundary.</summary>
/// <param name="Operand">Zero for the first operand and one for the second.</param>
/// <param name="Region">The zero-based region index within that operand.</param>
/// <param name="Hole">Null for the outer loop, or the zero-based index of the original hole.</param>
/// <param name="Segment">The zero-based segment index before winding changes or normalization.</param>
/// <param name="IsWhole">True when the entire original segment remains in the output boundary. False means a proved subpiece.</param>
public readonly record struct PlanarProfileBoundarySourceRecord(int Operand, int Region, int? Hole, int Segment, bool IsWhole);

/// <summary>Stores a planar Boolean result and the known origins of its boundary segments.</summary>
/// <param name="Region">The output region in the same order and representation as the geometry-only operation.</param>
/// <param name="OuterSources">One entry per outer segment. Null means the complete set was unavailable.</param>
/// <param name="HoleSources">One array per hole and one entry per segment within each hole, in output order.</param>
/// <remarks>Known entries are nonempty and ordered by original operand, region, loop and segment.</remarks>
public sealed record PlanarProfileRegionWithHistoryRecord(PlanarProfileRegionRecord Region,
    ImmutableArray<ImmutableArray<PlanarProfileBoundarySourceRecord>?> OuterSources,
    ImmutableArray<ImmutableArray<ImmutableArray<PlanarProfileBoundarySourceRecord>?>> HoleSources);
