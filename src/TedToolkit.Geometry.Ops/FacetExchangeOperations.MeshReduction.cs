// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the persistent mesh reduction entry in SolidCore Ops. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Reduces an indexed triangle mesh by collapsing edges into existing vertices.</summary>
    /// <param name="mesh">The source positions and oriented facets in model units.</param>
    /// <param name="targetTriangleCount">The nonnegative lower limit for collapses after exact duplicate cleanup.</param>
    /// <param name="result">The compact mesh and reduction counts on success.</param>
    /// <param name="refusal">The input or numeric failure, or <see cref="FacetMeshReductionRefusalRecord.None"/>.</param>
    /// <param name="cornerNormals">Optional finite vectors in triangle and corner order, one for every source index.</param>
    /// <param name="cancellationToken">Checks for cancellation before reading the mesh, during reduction, and before publishing the outcome.</param>
    /// <returns>True when the source is valid and a protected mesh can be returned.</returns>
    /// <remarks>The result can retain more triangles than the target when further collapses would change protected
    /// boundaries, cross a surface or violate a geometric guard. Exact duplicate faces can be removed independently of the target.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static bool TryReduceMesh(FacetMeshRecord mesh, int targetTriangleCount, [NotNullWhen(true)] out FacetMeshReductionRecord? result,
        out FacetMeshReductionRefusalRecord refusal, ImmutableArray<Coordinate3>? cornerNormals = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();
        Vector3d[]? normals = cornerNormals is { } vectors
            ? vectors.IsDefault ? [] : [.. vectors.Select(n => new Vector3d(n.X, n.Y, n.Z))]
            : null;
        var status = (FacetMeshReductionRefusalRecord)FacetMeshReduction.Reduce(ReadShell(mesh), normals, targetTriangleCount,
            cancellationToken, out var reduced);
        var output = reduced is null ? null : new FacetMeshReductionRecord(WriteShell(reduced.Mesh), reduced.Normals is { } kept
            ? [.. kept.Select(vector => Write(vector.AsPoint()))] : null, reduced.OriginalTriangles,
            reduced.RemovedDuplicateTriangles, reduced.IsClosed);
        cancellationToken.ThrowIfCancellationRequested();
        refusal = status;
        result = output;
        return result is not null;
    }
}
