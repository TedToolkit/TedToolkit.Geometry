// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/faceted_exchange.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Recovers portable planar polygon faces and shells from oriented source facets.</summary>
public static partial class FacetExchangeOperations
{
    /// <summary>Merges adjacent, consistently oriented facets on the same plane at the given precision.</summary>
    /// <param name="positions">The source facet positions in model units.</param>
    /// <param name="triangles">The source triangles, each indexing <paramref name="positions"/>.</param>
    /// <param name="precision">The positive, finite boundary resolution in model units. Planar adjacency uses one tenth of this value.</param>
    /// <param name="faces">The compact polygon face set on success, including a possibly empty set.</param>
    /// <param name="refusal">The reason recovery failed, or <see cref="FacetFaceRefusalRecord.None"/> on success.</param>
    /// <returns>True when the precision is valid and every input triangle with valid indices has finite positions.</returns>
    /// <remarks>Triangles with missing indices or collapsed corners are skipped. A region whose polygon boundaries
    /// cannot be resolved retains its original facets as needed. Recovered polygons reuse the source positions.</remarks>
    public static bool TryRecoverFlatFaces(ReadOnlySpan<Coordinate3> positions, ReadOnlySpan<FacetTriangleRecord> triangles,
        double precision, [NotNullWhen(true)] out FacetFacesRecord? faces, out FacetFaceRefusalRecord refusal)
    {
        var points = FacetFaceConverter.ToKernel(positions);
        var source = FacetFaceConverter.ToKernel(triangles);
        refusal = (FacetFaceRefusalRecord)FacetFaceRecovery.Recover(points, source, precision, out var recovered);
        faces = recovered is not null ? FacetFaceConverter.ToRecord(recovered) : null;
        return faces is not null;
    }

    /// <summary>Writes an open or closed component as one shell, or a non-manifold component as one shell per surviving facet.</summary>
    /// <param name="positions">The source facet positions in model units.</param>
    /// <param name="component">The component indexed over the given positions.</param>
    /// <param name="precision">The positive, finite boundary resolution in model units.</param>
    /// <param name="shells">The nonempty shell face sets in source order. The array is empty on refusal.</param>
    /// <param name="refusal">The reason recovery failed, or <see cref="FacetFaceRefusalRecord.None"/> on success.</param>
    /// <returns>True when face recovery succeeds for every input group, including when no face survives.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="component"/> is null.</exception>
    public static bool TryCreateComponentShells(ReadOnlySpan<Coordinate3> positions, FacetComponentRecord component, double precision,
        out ImmutableArray<FacetFacesRecord> shells, out FacetFaceRefusalRecord refusal)
    {
        ArgumentNullException.ThrowIfNull(component);
        shells = [];
        refusal = FacetFaceRefusalRecord.None;
        var points = FacetFaceConverter.ToKernel(positions);
        var source = FacetFaceConverter.ToKernel(component.Triangles.AsSpan());
        var individual = component.Closure == FacetClosure.NonManifold;
        var result = ImmutableArray.CreateBuilder<FacetFacesRecord>();
        var groups = individual ? source.Length : 1;
        for (var i = 0; i < groups; i++)
        {
            var group = individual ? source.AsSpan(i, 1) : source.AsSpan();
            refusal = (FacetFaceRefusalRecord)FacetFaceRecovery.Recover(points, group, precision, out var recovered);
            if (recovered is null)
                return false;
            if (recovered.Polygons.Length > 0)
                result.Add(FacetFaceConverter.ToRecord(recovered));
        }
        shells = result.ToImmutable();
        return true;
    }
}
