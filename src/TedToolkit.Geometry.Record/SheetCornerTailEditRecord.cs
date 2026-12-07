// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's corner-tail construction history. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Identifies an input outer segment in an edited panel's construction history.</summary>
/// <param name="Segment">The zero-based index in the input outer contour.</param>
/// <param name="IsWhole">True when the output retains the entire original segment.</param>
public readonly record struct SheetCornerTailParentRecord(int Segment, bool IsWhole);

/// <summary>Stores the edited panel and the construction history of its outer contour.</summary>
/// <param name="Region">The edited panel boundary and unchanged holes.</param>
/// <param name="OuterParents">The complete source set at each output segment index, or null when unavailable.</param>
public sealed record SheetCornerTailEditRecord(PlanarProfileRegionRecord Region,
    ImmutableArray<ImmutableArray<SheetCornerTailParentRecord>?> OuterParents);
