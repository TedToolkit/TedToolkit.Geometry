// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the winding-preserving geometry map in query/poly.rs::PolyBrep::transform.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

public sealed partial class PolygonBrep
{
    /// <summary>Applies a finite affine map to the polygon vertices.</summary>
    /// <param name="transform">The mapping, including any scale, rotation, reflection, or translation.</param>
    /// <returns>A transformed snapshot sharing the original topology, or the original for the identity.</returns>
    /// <remarks>Loop and radial order are preserved. Under a reflection, the recomputed normals and signed volume follow
    /// the transformed winding. Vertex, edge-use, and ordinary face tolerances scale with an upper bound on the linear map's stretch.
    /// The transformed faces can raise boundary tolerances where their deviation warrants it. A singular map can collapse geometry
    /// while the indexed topology remains defined.</remarks>
    /// <exception cref="ArgumentException">An affine coefficient is nonfinite or the homogeneous extension is projective.</exception>
    /// <exception cref="ArithmeticException">A transformed coordinate or tolerance exceeds the finite range.</exception>
    public PolygonBrep Transform(Transform3d transform)
    {
        if (transform == Transform3d.Identity)
            return this;
        if (!transform.Origin.IsFinite || !transform.XAxis.IsFinite || !transform.YAxis.IsFinite || !transform.ZAxis.IsFinite ||
            transform != transform.WithAffineExtension())
            throw new ArgumentException("The polygon transform must be finite and affine.", nameof(transform));

        var vertices = ImmutableArray.CreateBuilder<Point3d>(Vertices.Length);
        foreach (var vertex in Vertices)
        {
            var point = transform.Transform(vertex);
            if (!point.IsFinite)
                throw new ArithmeticException("A transformed polygon vertex exceeds the finite range.");
            vertices.Add(point);
        }

        var x = ScaledVector3d.From(transform.XAxis);
        var y = ScaledVector3d.From(transform.YAxis);
        var z = ScaledVector3d.From(transform.ZAxis);
        var stretch = Transform3d.MaximumStretchBound(x, y, z);
        var faces = Faces.Select(face => face with { Tolerance = Transform3d.ScaleTolerance(face.Tolerance, stretch) })
            .ToImmutableArray();
        var vertexTolerances = VertexTolerances.Select(value => Transform3d.ScaleTolerance(value, stretch)).ToImmutableArray();
        var edgeUseTolerances = EdgeUseTolerances.Select(value => Transform3d.ScaleTolerance(value, stretch)).ToImmutableArray();
        var geometry = TransformCornerGeometry(x, y, z);
        var result = new PolygonBrep(this, vertices.MoveToImmutable(), faces, vertexTolerances, _composites, edgeUseTolerances, geometry);
        return result.WithFaceDeviationTolerances(0, Faces.Length);
    }
}
