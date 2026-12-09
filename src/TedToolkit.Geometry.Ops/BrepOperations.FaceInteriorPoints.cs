// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::face_internal_point and Body::face_internal_points in solidcore-ops/src/measure.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds a strict interior point on a face of a portable body.</summary>
    /// <param name="body">The portable B-rep snapshot.</param>
    /// <param name="face">The face ID in the record's face order.</param>
    /// <param name="point">The sampled model-space point and its surface parameters, or default if no sample is found.</param>
    /// <param name="cancellationToken">Cancels before reconstruction or during the face search.</param>
    /// <returns>Whether the scan found a strict interior point.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArgumentException">The body record is invalid.</exception>
    /// <exception cref="NotSupportedException">The body uses an unsupported geometry representation.</exception>
    /// <exception cref="ArithmeticException">The surface or a trim cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public static bool TryGetFaceInteriorPoint(BrepRecord body, BrepFaceId face, out BrepFacePoint point,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var snapshot = BrepConverter.ToKernel(body);
        return snapshot.TryGetFaceInteriorPoint(face, out point, cancellationToken);
    }

    /// <summary>Finds a strict interior point for each selected face of a portable body.</summary>
    /// <param name="body">The portable B-rep snapshot.</param>
    /// <param name="faces">The face IDs in the requested result order. The list may be empty or contain repeated IDs.</param>
    /// <param name="cancellationToken">Cancels before reconstruction, between faces, or during a face search.</param>
    /// <returns>The sampled model-space points and surface parameters in the order supplied by <paramref name="faces"/>.</returns>
    /// <exception cref="ArgumentNullException">The body or face list is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is invalid.</exception>
    /// <exception cref="ArgumentException">The body record is invalid.</exception>
    /// <exception cref="NotSupportedException">The body uses an unsupported geometry representation.</exception>
    /// <exception cref="ArithmeticException">A surface or trim cannot be resolved at the available precision.</exception>
    /// <exception cref="InvalidOperationException">A requested face has no strict interior sample in the scan.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public static BrepFacePoint[] GetFaceInteriorPoints(BrepRecord body, IReadOnlyList<BrepFaceId> faces,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(faces);
        cancellationToken.ThrowIfCancellationRequested();
        var snapshot = BrepConverter.ToKernel(body);
        cancellationToken.ThrowIfCancellationRequested();

        var points = new BrepFacePoint[faces.Count];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[i];
            if (!snapshot.TryGetFaceInteriorPoint(face, out points[i], cancellationToken))
                throw new InvalidOperationException($"Face {face.Index} has no strict interior sample.");
        }

        cancellationToken.ThrowIfCancellationRequested();
        return points;
    }
}
