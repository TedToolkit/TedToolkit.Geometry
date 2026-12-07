// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the reusable geometry plans in solidcore-tess/src/plan.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Represents immutable mesh connectivity, shared positions, and surface samples for repeated evaluation.</summary>
public sealed class BrepTessellationPlan
{
    private readonly Brep _body;
    private readonly BrepMesh _topology;
    private readonly ImmutableArray<PlanVertex> _vertices;
    private readonly ImmutableArray<BrepTessellator.TriangleParameters> _corners;
    private readonly int[] _orientations;
    private readonly double? _normalTolerance;
    private readonly Transform3d _placement;

    internal BrepTessellationPlan(Brep body, BrepMesh topology, ImmutableArray<PlanVertex> vertices,
        ImmutableArray<BrepTessellator.TriangleParameters> corners, int[] orientations, double? normalTolerance, Transform3d placement)
    {
        _body = body;
        _topology = topology;
        _vertices = vertices;
        _corners = corners;
        _orientations = orientations;
        _normalTolerance = normalTolerance;
        _placement = placement;
    }

    /// <summary>Gets the number of welded mesh vertices.</summary>
    public int VertexCount => _vertices.Length;

    /// <summary>Gets the number of vertices kept at their shared or directly supplied positions.</summary>
    public int FixedVertexCount => _vertices.Count(vertex => !vertex.Face.HasValue);

    /// <summary>Gets the outward-wound triangles and their source face indices.</summary>
    public ImmutableArray<MeshTriangle> Triangles => _topology.Triangles;

    /// <summary>Gets the welded vertex indices of the samples on each source edge.</summary>
    public ImmutableArray<ImmutableArray<int>> EdgeVertices => _topology.EdgeVertices;

    /// <summary>Gets the source faces with retained triangles, in source face order.</summary>
    public ImmutableArray<bool> GetFacesWithTriangles()
    {
        var covered = new bool[_body.Faces.Length];
        foreach (var triangle in Triangles.AsSpan())
            covered[triangle.Face] = true;
        return ImmutableArray.Create(covered);
    }

    /// <summary>Gets the face parameters of each corner in the triangle's stored winding order.</summary>
    /// <param name="triangleIndex">The zero-based triangle index.</param>
    /// <returns>The three parameters in the source face chart, including periodic chart copies.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The triangle index is invalid.</exception>
    public (Point2d A, Point2d B, Point2d C) GetCornerParameters(int triangleIndex)
    {
        if ((uint)triangleIndex >= (uint)_corners.Length)
            throw new ArgumentOutOfRangeException(nameof(triangleIndex));
        var uv = _corners[triangleIndex];
        return (uv.A, uv.B, uv.C);
    }

    /// <summary>Evaluates surface samples and optional corner normals without rebuilding the mesh connectivity.</summary>
    /// <param name="cancellationToken">Cancels surface and corner evaluation.</param>
    /// <returns>The evaluated mesh with its original source indices, shared boundaries, and diagnostics.</returns>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    /// <exception cref="ArithmeticException">A placed point or normal is outside the finite coordinate range.</exception>
    public BrepMesh Evaluate(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var points = ImmutableArray.CreateBuilder<Coordinate3>(_vertices.Length);
        foreach (var vertex in _vertices.AsSpan())
        {
            cancellationToken.ThrowIfCancellationRequested();
            points.Add(vertex.Face is { } face ? EvaluateSurface(_body.GetFace(new(face)), vertex.Parameters) : vertex.Position);
        }
        var mesh = _topology with { Vertices = points.MoveToImmutable() };
        if (_normalTolerance is { } tolerance)
            mesh = BrepTessellator.EvaluateCornerNormals(_body, mesh, _orientations, _corners, tolerance, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return mesh.TransformRigid(_placement);
    }

    /// <summary>Adds a proper rigid placement while sharing the unchanged plan geometry and connectivity.</summary>
    /// <param name="transform">A finite rotation and translation applied after the current placement.</param>
    /// <returns>The placed plan.</returns>
    /// <exception cref="ArgumentException">The transform changes scale or handedness, or is nonfinite or non-affine.</exception>
    public BrepTessellationPlan TransformRigid(Transform3d transform)
    {
        BrepMesh.ValidateRigidPlacement(transform);
        var placement = _placement.Then(transform);
        BrepMesh.ValidateRigidPlacement(placement);
        return new(_body, _topology, _vertices, _corners, _orientations, _normalTolerance, placement);
    }

    internal readonly record struct PlanVertex(int? Face, Point2d Parameters, Coordinate3 Position);

    internal static Coordinate3 EvaluateSurface(BrepFace face, Point2d uv)
    {
        var point = TessellationSurfaceChart.AuthoredEvaluator(face).Evaluate(uv.X, uv.Y);
        return new(point.X, point.Y, point.Z);
    }
}
