// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the named first support in SolidCore's chamfer_sides operation.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers all four rim edges of a rectangular blind pocket with two support setbacks.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="cap">The planar face whose inner loop is the pocket rim and which receives the first setback.</param>
    /// <param name="edges">The four distinct rim edge IDs in the input record.</param>
    /// <param name="capSetback">The distance across the cap in model units, positive and at most 1e6.</param>
    /// <param name="wallSetback">The distance down each wall in model units, positive and at most 1e6.</param>
    /// <param name="chamfered">The verified portable solid on success.</param>
    /// <param name="chamferFaces">The bevel face IDs in the same order as the selected edges.</param>
    /// <param name="cancellationToken">Cancels processing and validation.</param>
    /// <returns>True when the complete bevel fits while keeping a strip of each original wall and passes full validation.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The cap, an edge ID or a setback is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The source record is invalid or the edge IDs contain duplicates.</exception>
    /// <exception cref="NotSupportedException">The source record cannot be decoded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferRectangularPocketPerimeter(BrepRecord body, BrepFaceId cap,
        ReadOnlySpan<BrepEdgeId> edges, double capSetback, double wallSetback,
        [NotNullWhen(true)] out BrepRecord? chamfered, out ImmutableArray<BrepFaceId> chamferFaces,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = null;
        chamferFaces = [];
        if (!(capSetback is > 0 and <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(capSetback));
        if (!(wallSetback is > 0 and <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(wallSetback));

        BrepConverter.ValidateRecord(body);
        if ((uint)cap.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(cap));
        var selected = new HashSet<BrepEdgeId>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)edge.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            if (!selected.Add(edge))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(edges));
        }
        if (edges.Length != 4)
            return false;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        const double tolerance = 1e-8;
        if (!source.TryChamferRectangularPocketStrip(edges, cap, capSetback, wallSetback, tolerance,
                cancellationToken, out var candidate, out var faces) ||
            WritePerimeterChamfer(candidate, cancellationToken) is not { } portable)
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        chamfered = portable;
        chamferFaces = [.. faces];
        return true;
    }
}
