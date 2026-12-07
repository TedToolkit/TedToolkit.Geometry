// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts subtract in SolidCore's faceted_exchange/difference.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Subtracts one oriented, piecewise planar source boundary from another.</summary>
    /// <param name="left">The outward-oriented boundary from which to subtract.</param>
    /// <param name="right">The outward-oriented boundary of the tool.</param>
    /// <param name="pointToPlaneTolerance">The positive finite distance used to classify points against planes.</param>
    /// <param name="cornerBudget">The maximum cumulative number of polygon corners classified during partitioning.</param>
    /// <param name="boundary">The original or resulting source boundary on success.</param>
    /// <param name="status">Whether the operation preserved the input, produced facets or encountered a refusal.</param>
    /// <returns>True if the operation is within its input and work bounds, including when the difference is empty.</returns>
    /// <remarks>A changed result contains individually sampled convex polygon fragments. Their coordinates can be
    /// sewn using <see cref="TryWeld"/> and the source model's specified tolerance.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="left"/> or <paramref name="right"/> is null.</exception>
    public static bool TrySubtract(FacetMeshRecord left, FacetMeshRecord right, double pointToPlaneTolerance, long cornerBudget,
        [NotNullWhen(true)] out FacetMeshRecord? boundary, out FacetDifferenceStatusRecord status)
    {
        ArgumentNullException.ThrowIfNull(left);
        ArgumentNullException.ThrowIfNull(right);
        status = (FacetDifferenceStatusRecord)FacetDifference.Subtract(
            FacetFaceConverter.ToKernel(left.Positions.AsSpan()), FacetFaceConverter.ToKernel(left.Triangles.AsSpan()),
            FacetFaceConverter.ToKernel(right.Positions.AsSpan()), FacetFaceConverter.ToKernel(right.Triangles.AsSpan()),
            pointToPlaneTolerance, cornerBudget, out var points, out var triangles);
        boundary = status switch
        {
            FacetDifferenceStatusRecord.Unchanged => left,
            FacetDifferenceStatusRecord.Facets => new([.. points.Select(Write)], WriteTriangles(triangles)),
            _ => null,
        };
        return boundary is not null;
    }
}
