// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight extrusion branch of SolidCore's mesh reconstruction. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Recognizes and reconstructs a certified straight extrusion from an indexed triangle mesh.</summary>
    /// <param name="mesh">The source mesh in model units, with closed ends and straight walls.</param>
    /// <param name="tolerance">The reconstruction tolerance in model units, from 1e-6 through 1.</param>
    /// <param name="body">The portable analytic body on success, with planar and cylindrical supports where certified.</param>
    /// <param name="cancellationToken">A token that may cancel reconstruction.</param>
    /// <returns>True when the mesh admits matching closed sections, certified walls and a valid extruded body.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static bool TryReconstructStraightExtrusion(FacetMeshRecord mesh, double tolerance,
        [NotNullWhen(true)] out BrepRecord? body, CancellationToken cancellationToken = default)
    {
        body = null;
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();
        if (FacetReconstructionInput.Prepare(ReadShell(mesh), tolerance, out var prepared, out var axes) != FacetReconstructionRefusal.None ||
            FacetReconstruction.TryStraightExtrusion(prepared, axes, tolerance, cancellationToken) is not { } extrusion)
            return false;
        body = BrepConverter.ToRecord(extrusion);
        return true;
    }

    /// <summary>Reconstructs a solid made of straight extrusions that meet at planar shoulders.</summary>
    /// <param name="mesh">The closed indexed triangle mesh in model units.</param>
    /// <param name="tolerance">The reconstruction tolerance in model units, from 1e-6 through 1.</param>
    /// <param name="body">The united portable body on success, with the verified part boundaries.</param>
    /// <param name="cancellationToken">A token that may cancel cutting, reconstruction or union.</param>
    /// <returns>True when planar cuts yield closed straight parts that can be reunited within the source volume allowance.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static bool TryReconstructShoulderedExtrusion(FacetMeshRecord mesh, double tolerance,
        [NotNullWhen(true)] out BrepRecord? body, CancellationToken cancellationToken = default)
    {
        body = null;
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();
        if (FacetReconstructionInput.Prepare(ReadShell(mesh), tolerance, out var prepared, out _) != FacetReconstructionRefusal.None ||
            FacetReconstruction.TryShoulderDecomposition(prepared, tolerance, cancellationToken) is not { } extrusion)
            return false;
        body = BrepConverter.ToRecord(extrusion);
        return true;
    }
}
