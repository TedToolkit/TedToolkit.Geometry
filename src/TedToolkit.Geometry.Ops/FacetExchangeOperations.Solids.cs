// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/mend.rs solid grouping by face contact. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Groups closed facet islands into solids where their oppositely oriented faces meet over an area.</summary>
    /// <param name="mesh">The source boundary, with any required repair already applied.</param>
    /// <returns>The grouped solid boundaries in component order. An open mesh or a boundary with a zero-volume sheet is returned whole.</returns>
    /// <remarks>For nearby islands that would need more than four million pair comparisons, the source algorithm groups
    /// them together without testing all face pairs.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static ImmutableArray<FacetMeshRecord> GetSolidGroups(FacetMeshRecord mesh) =>
        [.. FacetShells.GetSolids(ReadShell(mesh)).Select(WriteShell)];
}
