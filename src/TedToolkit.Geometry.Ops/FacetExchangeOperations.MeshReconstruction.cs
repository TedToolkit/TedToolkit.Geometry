// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic and faceted dispatch in SolidCore's mesh_reconstruction/mod.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Reconstructs a closed indexed mesh as an analytic solid or a solid with its original facets.</summary>
    /// <param name="mesh">The indexed source surface in model units. Coincident positions are welded before reconstruction.</param>
    /// <param name="tolerance">The finite reconstruction tolerance in model units, from 1e-6 through 1.</param>
    /// <param name="result">The portable solid and its certified representation on success.</param>
    /// <param name="refusal">The input or faceted reconstruction failure, or <see cref="FacetReconstructionRefusalRecord.None"/>.</param>
    /// <param name="cancellationToken">A token that may cancel recognition or body construction.</param>
    /// <returns>True when a closed solid is certified within the applicable reconstruction bounds.</returns>
    /// <remarks>Matching extrusions, shoulders and crossed circular bores are tried before preserving the mesh as planar faces.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static bool TryReconstructMesh(FacetMeshRecord mesh, double tolerance,
        [NotNullWhen(true)] out FacetMeshReconstructionRecord? result, out FacetReconstructionRefusalRecord refusal,
        CancellationToken cancellationToken = default)
    {
        result = null;
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();
        refusal = (FacetReconstructionRefusalRecord)FacetReconstructionInput.Prepare(ReadShell(mesh), tolerance,
            out var prepared, out var axes);
        if (refusal != FacetReconstructionRefusalRecord.None)
            return false;
        var analytic = FacetReconstruction.TryExtrusion(prepared, axes, tolerance, cancellationToken) ??
            FacetReconstruction.TryShoulderDecomposition(prepared, tolerance, cancellationToken) ??
            FacetReconstruction.TryCrossedExtrusions(prepared, axes, tolerance, cancellationToken);
        if (analytic is not null)
        {
            result = new(BrepConverter.ToRecord(analytic), FacetMeshReconstructionKind.Analytic);
            return true;
        }
        if (!TryCreateFacetedSolid(prepared, out var faceted, out refusal, cancellationToken))
            return false;
        result = new(faceted, FacetMeshReconstructionKind.Faceted);
        return true;
    }
}
