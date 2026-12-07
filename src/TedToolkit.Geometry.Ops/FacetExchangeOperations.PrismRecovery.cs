// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted prism recovery in faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Recovers a rectangular prism whose eight corners span three perpendicular edges.</summary>
    /// <param name="positions">The source face corners. Positions differing by less than 0.001 on each axis count as one.</param>
    /// <param name="prism">The recovered local section, depth and placement on success.</param>
    /// <returns>True when the eight retained corners agree with the same rectangular prism.</returns>
    public static bool TryRecoverBox(ReadOnlySpan<Coordinate3> positions, [NotNullWhen(true)] out RecoveredFacetPrismRecord? prism)
    {
        prism = WritePrism(FacetPrismRecovery.RecoverBox(FacetFaceConverter.ToKernel(positions)));
        return prism is not null;
    }

    /// <summary>Recovers a straight single-outline prism from a welded, outward-oriented facet mesh.</summary>
    /// <param name="mesh">The source boundary with correctly wound triangles and shared vertex indices.</param>
    /// <param name="prism">The recovered local section, depth and placement on success.</param>
    /// <returns>True when the boundary has compatible cap and side normals and the reconstructed volume agrees with the source mesh.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryRecoverPrism(FacetMeshRecord mesh, [NotNullWhen(true)] out RecoveredFacetPrismRecord? prism) =>
        TryRecoverPrism(mesh, Measure(mesh).SignedVolume, out prism);

    /// <summary>Recovers a straight single-outline prism using a supplied enclosed volume.</summary>
    /// <param name="mesh">The source boundary with correctly wound triangles and shared vertex indices.</param>
    /// <param name="volume">The positive volume to verify against the recovered prism.</param>
    /// <param name="prism">The recovered local section, depth and placement on success.</param>
    /// <returns>True when the source faces and the requested volume agree on a prism.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryRecoverPrism(FacetMeshRecord mesh, double volume, [NotNullWhen(true)] out RecoveredFacetPrismRecord? prism)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        var points = FacetFaceConverter.ToKernel(mesh.Positions.AsSpan());
        var triangles = FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan());
        prism = WritePrism(FacetPrismRecovery.RecoverFromFaces(points, triangles, volume));
        return prism is not null;
    }

    private static RecoveredFacetPrismRecord? WritePrism(RecoveredFacetPrism? result) => result is { } recovered
        ? new([.. recovered.Section.Select(p => new Coordinate2(p.X, p.Y))], recovered.Depth,
            new(Write(recovered.Origin), Write(recovered.XAxis.AsPoint()), Write(recovered.ZAxis.AsPoint())))
        : null;
}
