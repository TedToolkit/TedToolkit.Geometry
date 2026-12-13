// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Blend::Curvature in SolidCore's selected-edge operation for one coaxial through-bore rim.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Tries to insert an order-two equal-area round on a closed through-bore rim.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">The closed circular edge around an opening on the planar cap.</param>
    /// <param name="radius">The finite sizing radius, greater than 10⁻¹² model units.</param>
    /// <param name="rounded">The new solid on success.</param>
    /// <param name="roundFace">The inserted curvature-continuous face ID on success.</param>
    /// <param name="cancellationToken">Cancels preparation and geometric validation.</param>
    /// <returns>True when a retained cylindrical bore in a rectangular affine plate has room for both contact rails.</returns>
    /// <remarks>The curvature section is swept about the original bore axis and uses the authored circular rim clock.
    /// The round uses a rational spline with the retained support charts. A proved order-two definition is carried in the record.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or radius is out of range.</exception>
    /// <exception cref="ArgumentException">The source record fails topology or geometry validation.</exception>
    /// <exception cref="ArithmeticException">Strict source conversion or validation requires unsupported coordinate precision.</exception>
    /// <exception cref="NotSupportedException">The source record has an unsupported geometry representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundEdgeWithCurvatureContinuity(BrepRecord body, BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepFaceId roundFace, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        roundFace = default;
        if (body.Edges.IsDefault)
            throw new ArgumentException("The input record requires an edge table.", nameof(body));
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(radius > 1e-12 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        try
        {
            // The order-two section has the same contact rails as the circular section. Reuse the validated
            // retained cap and wall trims, then replace the temporary round surface and its seam.
            if (!source.TryReadRetainedCurvatureBore(edge, radius, CircularRimProofReach, cancellationToken, out var guide) ||
                !TryRoundSelectedEdges(body, [new(edge, radius)], out var scaffoldRecord, out var faces, cancellationToken) ||
                faces.Length != 1 || faces[0].Index != body.Faces.Length)
                return false;
            var scaffold = BrepConverter.ToKernel(scaffoldRecord, validateTopology: true);
            var candidate = scaffold.TryReplaceCircularBoreSection(faces[0], guide, radius, CircularRimProofReach, source, edge,
                cancellationToken);
            if (candidate is null)
                return false;
            var record = BrepConverter.ToRecordWithRadialUses(candidate);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            cancellationToken.ThrowIfCancellationRequested();
            roundFace = faces[0];
            rounded = record;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
