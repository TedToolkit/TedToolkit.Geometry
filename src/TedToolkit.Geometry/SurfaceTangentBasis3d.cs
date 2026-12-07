// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smsurf_DropVectors and smgu_VecLinCombTwoVectors in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The Cartesian first partials defining the local UV tangent basis.</summary>
/// <param name="DerivativeU">The first U partial.</param>
/// <param name="DerivativeV">The first V partial.</param>
public readonly record struct SurfaceTangentBasis3d(Vector3d DerivativeU, Vector3d DerivativeV)
{
    /// <summary>Projects a spatial vector orthogonally onto the tangent plane and expresses it in UV coordinates.</summary>
    /// <param name="vector">A finite spatial vector.</param>
    /// <param name="projection">The U and V coefficients, or the default value on failure.</param>
    /// <returns>Whether the tangent basis and result define a finite, unique projection.</returns>
    public bool TryProject(Vector3d vector, out Vector2d projection)
    {
        ReadOnlySpan<Vector3d> source = [vector];
        Span<Vector2d> result = stackalloc Vector2d[1];
        var resolved = TryProject(source, result);
        projection = resolved ? result[0] : default;
        return resolved;
    }

    /// <summary>Projects spatial vectors onto the tangent plane and expresses them in UV coordinates.</summary>
    /// <param name="vectors">The finite spatial vectors to project.</param>
    /// <param name="destination">A span large enough for one result per input.</param>
    /// <returns>Whether every vector has finite UV coordinates in a unique tangent basis.</returns>
    /// <remarks>On failure the destination is preserved. On success only the prefix corresponding to the inputs is written.</remarks>
    /// <exception cref="ArgumentException">The destination is shorter than the input span.</exception>
    public bool TryProject(ReadOnlySpan<Vector3d> vectors, Span<Vector2d> destination)
    {
        ValidateDestination(vectors, destination);
        return DerivativeU.IsFinite && DerivativeV.IsFinite &&
            ProjectCore(ScaledVector3d.From(DerivativeU), ScaledVector3d.From(DerivativeV), vectors, destination);
    }

    internal static void ValidateDestination(ReadOnlySpan<Vector3d> vectors, Span<Vector2d> destination)
    {
        if (destination.Length < vectors.Length)
            throw new ArgumentException("Provide space for one projection per input vector.", nameof(destination));
    }

    internal static bool ProjectCore(
        ScaledVector3d du, ScaledVector3d dv, ReadOnlySpan<Vector3d> vectors, Span<Vector2d> destination)
    {
        var normal = du.Cross(dv);
        if (normal.IsZero)
            return false;

        // The dual vectors isolate the U and V coefficients and annihilate
        // the normal component. Using the cross product preserves the
        // metric determinant even when the tangents are closely aligned.
        var determinant = normal.Dot(normal);
        var dualU = dv.Cross(normal);
        var dualV = normal.Cross(du);
        Span<Vector2d> result = vectors.Length <= 32
            ? stackalloc Vector2d[vectors.Length]
            : new Vector2d[vectors.Length];
        for (var i = 0; i < vectors.Length; i++)
        {
            if (!vectors[i].IsFinite)
                return false;
            var vector = ScaledVector3d.From(vectors[i]);
            var u = dualU.Dot(vector).Divide(determinant).ToDouble();
            var v = dualV.Dot(vector).Divide(determinant).ToDouble();
            if (!double.IsFinite(u) || !double.IsFinite(v))
                return false;
            result[i] = new(u, v);
        }

        result.CopyTo(destination);
        return true;
    }
}
