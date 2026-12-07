// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's source mesh operations in faceted_exchange/mesh.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Welds source positions in source order and drops triangles whose corners become identical.</summary>
    /// <param name="mesh">The source mesh to weld.</param>
    /// <param name="tolerance">The positive, finite weld distance in source units. Twice this value must be finite.</param>
    /// <param name="welded">The welded mesh on success.</param>
    /// <returns>True when the tolerance, positions and triangle indices are valid.</returns>
    /// <remarks>Only retained positions can accept a weld. Welding never moves a retained position.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryWeld(FacetMeshRecord mesh, double tolerance, [NotNullWhen(true)] out FacetMeshRecord? welded)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        welded = null;
        if (!FacetSourceMesh.TryWeld(FacetFaceConverter.ToKernel(mesh.Positions.AsSpan()),
                FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan()), tolerance, out var points, out var triangles))
            return false;
        welded = new([.. points.Select(Write)], [.. triangles.Select(t => new FacetTriangleRecord(t.A, t.B, t.C))]);
        return true;
    }

    /// <summary>Measures a source triangle mesh in its original units.</summary>
    /// <param name="mesh">The indexed source mesh.</param>
    /// <returns>The signed volume, surface area, center, bounds and directed edge balance.</returns>
    /// <remarks>Signed volume and volume center have their solid meaning for a closed, consistently wound boundary.
    /// Triangles with missing indices are ignored by the integrals and fail the edge balance check.
    /// Closure uses coordinate bins of 0.001 source units with signed edge counts, so it can accept multiple balanced uses.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static FacetMeshMeasurementsRecord Measure(FacetMeshRecord mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        var (volume, area, center, bounds, closed) = FacetSourceMesh.Measure(
            FacetFaceConverter.ToKernel(mesh.Positions.AsSpan()), FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan()), 1_000);
        return new(volume, area, Write(center),
            bounds is { } extent ? new FacetMeshBoundsRecord(Write(extent.Min), Write(extent.Max)) : null, closed);
    }

    /// <summary>Reverses the source mesh if its signed volume is negative.</summary>
    /// <param name="mesh">The indexed source mesh.</param>
    /// <returns>The input mesh or a copy with reversed winding.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static FacetMeshRecord WithOutwardOrientation(FacetMeshRecord mesh) =>
        Measure(mesh).SignedVolume < 0 ? mesh.WithReversedOrientation() : mesh;

    private static Coordinate3 Write(Point3d point) => new(point.X, point.Y, point.Z);
}
