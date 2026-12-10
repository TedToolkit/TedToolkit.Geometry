// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the named support of SolidCore's chamfer_sides operation.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers a complete orthogonal three-edge corner with two setbacks on each edge.</summary>
    /// <param name="body">The source convex planar solid with straight, unit-interval edges.</param>
    /// <param name="requests">The three distinct edges and the first incident support of each edge in the source record.
    /// Specify the two distances with <see cref="ChamferSize.FromSetbacks"/>.</param>
    /// <param name="chamfered">The closed portable solid on success.</param>
    /// <param name="chamferFaces">The three bevel faces in request order on success.</param>
    /// <param name="tolerance">The finite positive model distance for checking the rebuilt boundary.</param>
    /// <param name="cancellationToken">Cancels preparation, reconstruction or validation.</param>
    /// <returns>True when all three bevels fit and meet at a common mitre. The source remains unchanged.</returns>
    /// <exception cref="ArgumentNullException">The source or a request's size is null.</exception>
    /// <exception cref="ArgumentException">The record is invalid or an edge was picked more than once.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selection ID or the tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The source record cannot be decoded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferTrihedralCorner(BrepRecord body, ReadOnlySpan<BrepChamferRequest> requests,
        [NotNullWhen(true)] out BrepRecord? chamfered, out ImmutableArray<BrepFaceId> chamferFaces,
        double tolerance = 1e-8, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        chamfered = null;
        chamferFaces = [];
        BrepConverter.ValidateRecord(body);
        var selected = new HashSet<BrepEdgeId>();
        foreach (var request in requests)
        {
            if ((uint)request.Edge.Index >= (uint)body.Edges.Length || (uint)request.FirstSupport.Index >= (uint)body.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(requests));
            ArgumentNullException.ThrowIfNull(request.Size);
            if (!selected.Add(request.Edge))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(requests));
        }
        if (requests.Length != 3 || body.Edges.Any(edge => edge.CurveLabel is not null) ||
            body.Faces.Any(face => face.SurfaceLabel is not null))
            return false;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.TryInsertNamedTrihedralChamferMitre(requests, out var candidate, out var bevels, tolerance, cancellationToken) ||
            WritePerimeterChamfer(candidate, cancellationToken) is not { } portable)
            return false;

        chamfered = portable;
        chamferFaces = [.. bevels];
        return true;
    }
}
