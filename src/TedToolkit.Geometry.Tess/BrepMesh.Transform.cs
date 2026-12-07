// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rigid placement of solidcore-tess/src/plan.rs::TessPlan::transformed.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Places an existing mesh by a proper rigid transform.</summary>
    /// <param name="transform">A finite rotation and translation, including the identity.</param>
    /// <returns>A mesh with transformed positions and corner normals and the original connectivity.</returns>
    /// <remarks>Shared edge positions are transformed once through their vertex indices.
    /// Source indices and measured error reports carry through the rigid placement.</remarks>
    /// <exception cref="ArgumentException">The transform is nonfinite, non-affine, or changes handedness or scale.</exception>
    /// <exception cref="ArithmeticException">A transformed position or normal exceeds the finite range.</exception>
    public BrepMesh TransformRigid(Transform3d transform)
    {
        if (transform == Transform3d.Identity)
            return this;
        ValidateRigidPlacement(transform);

        var positions = ImmutableArray.CreateBuilder<Coordinate3>(Vertices.Length);
        foreach (var vertex in Vertices.AsSpan())
        {
            var moved = transform.Transform(new Point3d(vertex.X, vertex.Y, vertex.Z));
            if (!moved.IsFinite)
                throw new ArithmeticException("A placed mesh vertex exceeds the finite range.");
            positions.Add(new(moved.X, moved.Y, moved.Z));
        }
        var normals = CornerNormals.IsDefaultOrEmpty
            ? CornerNormals
            : CornerNormals.Select(n => new MeshTriangleNormals(Rotate(n.A), Rotate(n.B), Rotate(n.C))).ToImmutableArray();
        return this with { Vertices = positions.MoveToImmutable(), CornerNormals = normals };

        Vector3d? Rotate(Vector3d? normal)
        {
            if (normal is not { } value)
                return null;
            var moved = transform.Transform(value);
            return moved.IsFinite ? moved : throw new ArithmeticException("A placed mesh normal exceeds the finite range.");
        }
    }

    internal static void ValidateRigidPlacement(Transform3d transform)
    {
        if (!transform.Origin.IsFinite || transform != transform.WithAffineExtension() ||
            !transform.IsUnitOrthonormal() || !transform.IsOrthogonal())
            throw new ArgumentException("A finite proper rigid transform is required.", nameof(transform));
    }
}
