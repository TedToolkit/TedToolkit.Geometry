// SPDX-FileCopyrightText: Copyright (c) 2026 The SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/backend/nets.rs::face_net and edit_net.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads the face control net of a portable body with an explicit point budget.</summary>
    /// <param name="body">The portable snapshot.</param>
    /// <param name="face">The face ID in the snapshot.</param>
    /// <param name="maxPoints">The inclusive maximum number of points in the returned net.</param>
    /// <param name="convertToFreeform">Allows an exact conversion when there is no authored spline.</param>
    /// <returns>The portable support and its net properties, or a typed read refusal.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The point budget is negative.</exception>
    public static FaceControlNetRead<SplineSurfaceRecord> ReadFaceControlNet(BrepRecord body, BrepFaceId face,
        int maxPoints, bool convertToFreeform = false)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentOutOfRangeException.ThrowIfNegative(maxPoints);
        if (face.Index < 0 || face.Index >= body.Faces.Length)
            return new(face, body.Faces.Length, maxPoints, null, 0, FaceControlNetRefusal.NoFace, null);

        try
        {
            var read = BrepConverter.ToKernel(body).ReadFaceControlNet(face, maxPoints, convertToFreeform);
            var surface = read.Surface is { } spline ? (SplineSurfaceRecord)SurfaceConverter.ToRecord(spline) : null;
            return new(face, read.FaceCount, maxPoints, read.Kind, read.PointCount, read.Refusal, surface)
            {
                Rational = read.Rational,
                Trimmed = read.Trimmed,
                SameSense = read.SameSense,
                Clamped = read.Clamped,
                Periodic = read.Periodic,
                Ties = read.Ties,
            };
        }
        catch (Exception error) when (error is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return new(face, body.Faces.Length, maxPoints, null, 0, FaceControlNetRefusal.Unreadable, null);
        }
    }
}
