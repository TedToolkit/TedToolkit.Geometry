// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bound trim acceptance in surface/trim_srf_cache.rs and ray registration from a prepared cache.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Prepares an immutable ray index over selected spline faces and their trim domains.</summary>
    /// <param name="bounds">Finite positive-volume grid bounds enclosing the padded surface patches.</param>
    /// <param name="dimensions">The positive cell count along each grid axis.</param>
    /// <param name="faces">The face IDs in this snapshot. Repeated IDs are registered once.</param>
    /// <param name="options">The geometric subdivision controls.</param>
    /// <param name="padding">The finite nonnegative expansion of each registration box in model units.</param>
    /// <param name="cancellationToken">Cancels preparation.</param>
    /// <returns>An index reporting the source face and original surface UV at each accepted contact.</returns>
    /// <remarks>Trim interiors and boundaries are eligible. Exterior patches are pruned during preparation
    /// and remaining hits are checked against the face loops. Normals follow the underlying surface orientation.</remarks>
    /// <exception cref="ArgumentException">The grid bounds do not enclose the registered patches.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, dimension, padding, or subdivision control is invalid.</exception>
    /// <exception cref="ArithmeticException">A required patch or trim cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public GeometryRayIndex<BrepFaceId> CreateFaceRayIndex(Bounds3d bounds, VoxelIndex dimensions,
        ReadOnlySpan<BrepFaceId> faces, SurfaceSubdivisionOptions options = default, double padding = 1e-4,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(padding >= 0 && double.IsFinite(padding)))
            throw new ArgumentOutOfRangeException(nameof(padding));
        var prepared = new Dictionary<BrepFaceId, PreparedBrepFaceQueries>(faces.Length);
        var patches = new List<VoxelGridElement<SurfaceGridPatch<BrepFaceId>>>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (prepared.ContainsKey(face))
                continue;
            var query = PrepareFaceQueries(face);
            var tree = query.CreateSubdivisionTree(options, cancellationToken: cancellationToken);
            prepared.Add(face, query);
            patches.AddRange(SurfaceGridPatch<BrepFaceId>.ExpandHierarchy(face, GetFace(face).Surface, tree, padding));
        }
        return new(bounds, dimensions, CollectionsMarshal.AsSpan(patches), [],
            (patch, uv) => prepared[patch.Owner].ContainsChartPoint(uv));
    }
}
