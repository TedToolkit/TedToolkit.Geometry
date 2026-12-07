// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact shell orientation in SolidCore's faceted_exchange/mend.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Checks exact spatial closure with exactly two oppositely oriented uses of each triangle edge.</summary>
    /// <param name="mesh">The source triangular boundary. Equal positions share a corner even when their indices differ.</param>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool IsExactlyClosed(FacetMeshRecord mesh) => FacetShells.IsExactlyClosed(ReadShell(mesh));

    /// <summary>Partitions an exactly closed mesh into components with shared corner positions.</summary>
    /// <param name="mesh">The source triangle boundary.</param>
    /// <returns>The closed components in source order, or the entire mesh when it is open.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static ImmutableArray<FacetMeshRecord> GetClosedIslands(FacetMeshRecord mesh) =>
        [.. FacetShells.GetIslands(ReadShell(mesh)).Select(WriteShell)];

    /// <summary>Assigns each inward shell to the smallest outward shell that encloses it.</summary>
    /// <param name="shells">The disjoint shell boundaries in source order.</param>
    /// <param name="owners">The owner index of each cavity or null for a shell with no owner. The array is empty on refusal.</param>
    /// <returns>True when any tested owner shell has finite referenced positions and valid triangle indices.</returns>
    /// <exception cref="ArgumentNullException">An entry in <paramref name="shells"/> is null.</exception>
    public static bool TryAssignCavityOwners(ReadOnlySpan<FacetMeshRecord> shells, out ImmutableArray<int?> owners)
    {
        var source = new FacetShellData[shells.Length];
        for (var i = 0; i < source.Length; i++)
            source[i] = ReadShell(shells[i]);
        var accepted = FacetShells.TryAssignCavities(source, out var indices);
        owners = [.. indices];
        return accepted;
    }

    /// <summary>Welds and orients a source boundary while preserving inward shells that bound a cavity.</summary>
    /// <param name="mesh">The source triangle mesh.</param>
    /// <param name="boundary">The corrected boundary on success.</param>
    /// <returns>True when the source mesh has finite positions and valid triangle indices.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryOrientMaterialBoundary(FacetMeshRecord mesh, [NotNullWhen(true)] out FacetMeshRecord? boundary)
    {
        var accepted = FacetShells.TryOrientMaterialBoundary(ReadShell(mesh), out var result);
        boundary = accepted ? WriteShell(result) : null;
        return accepted;
    }

    private static FacetShellData ReadShell(FacetMeshRecord mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        return new(FacetFaceConverter.ToKernel(mesh.Positions.AsSpan()), FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan()));
    }

    private static FacetMeshRecord WriteShell(FacetShellData source) =>
        new([.. source.Points.Select(Write)], WriteTriangles(source.Triangles));
}
