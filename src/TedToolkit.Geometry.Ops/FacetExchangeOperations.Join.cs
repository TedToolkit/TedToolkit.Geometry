// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source facet mesh join in SolidCore's faceted_exchange/mend.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Joins source triangle meshes and repairs their shared faces and open seams where possible.</summary>
    /// <param name="parts">The source parts in the order they were read.</param>
    /// <returns>The combined facet boundary, which can contain open sheets and separate closed solids.</returns>
    /// <remarks>Faces that can be repaired are sewn with the source interchange tolerances. Touching edge fans
    /// may receive separate corner positions differing by the smallest representable increment.</remarks>
    /// <exception cref="ArgumentNullException">An entry in <paramref name="parts"/> is null.</exception>
    public static FacetMeshRecord JoinMeshes(ReadOnlySpan<FacetMeshRecord> parts)
    {
        var source = new FacetShellData[parts.Length];
        for (var i = 0; i < source.Length; i++)
            source[i] = ReadShell(parts[i]);
        return WriteShell(FacetMeshRepair.Join(source));
    }
}
