// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source mesh preparation in SolidCore's mesh_reconstruction/mod.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Welds and validates a closed source mesh for geometric reconstruction.</summary>
    /// <param name="mesh">The original indexed mesh in source units.</param>
    /// <param name="tolerance">The reconstruction tolerance in source units, from 1e-6 through 1.</param>
    /// <param name="prepared">The welded mesh and candidate directions ordered by descending supported area.</param>
    /// <param name="refusal">The reason preparation failed, or <see cref="FacetReconstructionRefusalRecord.None"/>.</param>
    /// <returns>True when preparation retains a closed mesh with a consistent orientation.</returns>
    /// <remarks>Open edges, degenerate geometry and excessive source sizes may be refused.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryPrepareMeshReconstruction(FacetMeshRecord mesh, double tolerance,
        [NotNullWhen(true)] out FacetReconstructionInputRecord? prepared, out FacetReconstructionRefusalRecord refusal)
    {
        refusal = (FacetReconstructionRefusalRecord)FacetReconstructionInput.Prepare(ReadShell(mesh), tolerance,
            out var source, out var axes);
        prepared = refusal == FacetReconstructionRefusalRecord.None
            ? new(WriteShell(source), [.. axes.Select(axis => new FacetReconstructionAxisRecord(Write(axis.Direction.AsPoint()), axis.DoubledArea))])
            : null;
        return prepared is not null;
    }
}
