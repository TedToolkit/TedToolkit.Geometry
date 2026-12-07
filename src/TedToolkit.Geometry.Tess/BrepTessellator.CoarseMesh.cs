// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded coarse mesh policy in solidcore-tess/src/preview.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    /// <summary>Creates a coarse mesh within a shared triangle budget.</summary>
    /// <param name="record">The portable body, including sheets and wire topology.</param>
    /// <param name="remainingTriangles">The available triangle count, reduced by the output count on success.</param>
    /// <param name="mesh">The complete mesh on success, or null when the budget or finite-position check fails.</param>
    /// <param name="detail">The requested detail level, clamped to the range from one to eight.</param>
    /// <returns>True when the complete mesh fits in the budget and has finite positions.</returns>
    /// <remarks>Each face counts toward admission before meshing. The tessellator charges the actual triangle count
    /// after meshing. A refusal leaves the budget unchanged. The mesh includes wire and vertex geometry.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The budget is negative or the body diagonal is infinite.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">A geometric entity cannot be evaluated.</exception>
    public static bool TryCreateCoarseMesh(BrepRecord record, ref int remainingTriangles,
        [NotNullWhen(true)] out BrepMesh? mesh, int detail = 1)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentOutOfRangeException.ThrowIfNegative(remainingTriangles);
        mesh = null;
        if (record.Faces.Length > remainingTriangles)
            return false;

        var body = BrepConverter.ToKernel(record);
        var bounds = body.GetBounds();
        var size = bounds.IsInitial ? 0 : bounds.Size.Length;
        var options = MeshTolerance.ForCoarseSize(size, detail).ToOptions(size);
        var candidate = new Plan(body, options: options).Build(includeOpenGeometry: true);
        if (!TryChargeCoarseMesh(candidate, ref remainingTriangles))
            return false;
        mesh = candidate;
        return true;
    }

    internal static bool TryChargeCoarseMesh(BrepMesh mesh, ref int remainingTriangles)
    {
        if (mesh.Triangles.Length > remainingTriangles ||
            mesh.Vertices.Any(point => !(double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z))))
            return false;
        remainingTriangles -= mesh.Triangles.Length;
        return true;
    }
}
