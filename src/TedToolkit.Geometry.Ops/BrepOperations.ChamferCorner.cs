// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the complete chamfer-corner case of solidcore-ops/src/blend.rs::blend_ordered.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers a complete corner fan of three to six edges and closes the junction.</summary>
    /// <param name="body">The source solid in its portable topology order.</param>
    /// <param name="vertex">The common vertex in the input record.</param>
    /// <param name="edges">Distinct edge IDs in the input record and each setback along both supports, greater than zero and at most 1e6 model units.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the rebuilt boundary.</param>
    /// <param name="cancellationToken">Cancels sizing, construction or boundary verification.</param>
    /// <returns>The rebuilt body and its closing face IDs in the result record, or <see langword="null"/> when the corner is unsupported.</returns>
    /// <remarks>
    /// The source must be a convex polygonal solid. A three-edge fan and supported coplanar rail crossings close with one planar facet.
    /// A supported skew ring of four crossings closes with one bilinear patch. Skew rings of five or six
    /// crossings require a strictly convex projection and a strictly triangulated outer hull and close with
    /// one bilinear face per crossing. These faces are returned in outward ring order independently of the edge selection order.
    /// Each selected edge keeps its own setback. The returned face IDs describe the junction as a whole.
    /// The source record is preserved, and retained support faces keep their mass attributes. The rebuild
    /// accepts unlabelled geometry and edges and vertices without mass attributes.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The body record is invalid or the edge selection is empty or contains duplicates.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, setback, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A stored curve or surface has an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static (BrepRecord Body, ImmutableArray<BrepFaceId> CornerFaces)? ChamferCorner(BrepRecord body,
        BrepVertexId vertex, ReadOnlySpan<(BrepEdgeId Edge, double Setback)> edges, double tolerance = 1e-8,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        BrepConverter.ValidateRecord(body);
        if ((uint)vertex.Index >= (uint)body.Vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if (edges.IsEmpty)
            throw new ArgumentException("At least one edge is required.", nameof(edges));

        var selected = new HashSet<BrepEdgeId>();
        foreach (var (edge, setback) in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)edge.Index >= (uint)body.Edges.Length || !(setback is > 0 and <= 1e6))
                throw new ArgumentOutOfRangeException(nameof(edges), "Each edge ID and setback must be valid.");
            if (!selected.Add(edge))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(edges));
        }

        // Import can discard an unproved analytic label. The corner rebuild requires the authored metadata to be supported.
        if (edges.Length is < 3 or > 6 || body.Vertices.Any(item => item.MassAttribute.HasValue) ||
            body.Edges.Any(item => item.MassAttribute.HasValue || item.CurveLabel is not null) ||
            body.Faces.Any(item => item.SurfaceLabel is not null || item.ProceduralBlend is not null ||
                item.ScrewSweep is not null || item.Draft is not null))
            return null;

        var source = BrepConverter.ToKernel(body);
        Span<BrepEdgeChamfer> chamfers = stackalloc BrepEdgeChamfer[edges.Length];
        try
        {
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (edge, setback) = edges[i];
                if (!source.TryGetChamferSupports(edge, out var supports))
                    return null;
                var dimensions = new SetbackChamfer(setback, setback, supports.WedgeAngleRadians);
                chamfers[i] = new(edge, dimensions.GetNormalOffsets().First);
            }
        }
        catch (Exception error) when (error is InvalidOperationException or ArithmeticException)
        {
            return null;
        }

        ImmutableArray<BrepFaceId> cornerFaces;
        if (source.TryInsertPlanarChamferFacet(vertex, chamfers, out var rebuilt, out var corner, tolerance, cancellationToken) ||
            (edges.Length == 4 && source.TryInsertBilinearChamferCorner(vertex, chamfers, out rebuilt, out corner, tolerance, cancellationToken)))
        {
            cornerFaces = [corner];
        }
        else if (edges.Length < 5 ||
            !source.TryInsertBilinearChamferCornerFan(vertex, chamfers, out rebuilt, out cornerFaces, tolerance, cancellationToken))
        {
            return null;
        }

        cancellationToken.ThrowIfCancellationRequested();
        var record = BrepConverter.ToRecordWithRadialUses(rebuilt);
        BrepConverter.ValidateRecord(record);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, cornerFaces);
    }
}
