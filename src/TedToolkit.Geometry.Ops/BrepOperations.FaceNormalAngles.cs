// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::face_normal_angle_interval in solidcore-ops/src/measure.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Encloses the angles between a reference direction and the outward normals of a portable face.</summary>
    /// <param name="body">The portable body containing the face and its uses.</param>
    /// <param name="face">The index in the body's face order.</param>
    /// <param name="direction">The finite reference direction. Its length does not affect the result.</param>
    /// <param name="cancellationToken">Cancels the trim and normal bounds.</param>
    /// <returns>An interval in radians, or null when the calculation is inconclusive or the direction has zero length.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The direction is nonfinite or the body record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    /// <exception cref="NotSupportedException">The face has no resolvable outward use.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public static ParameterInterval? GetFaceNormalAngleEnclosure(BrepRecord body, int face, Vector3d direction,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!double.IsFinite(direction.X) || !double.IsFinite(direction.Y) || !double.IsFinite(direction.Z))
            throw new ArgumentException("A finite reference direction is required.", nameof(direction));
        return BrepConverter.ToKernel(body).GetFaceNormalAngleEnclosure(new BrepFaceId(face), direction, cancellationToken);
    }
}
