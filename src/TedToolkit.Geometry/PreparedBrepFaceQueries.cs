// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface_cache/face_context.rs to immutable B-rep snapshots and typed IDs.

namespace TedToolkit.Geometry;

/// <summary>Represents reusable trim and boundary queries bound to one face in an immutable B-rep.</summary>
/// <remarks>Concurrent reads can share this object. A subdivision tree, when requested, belongs to its caller.</remarks>
public sealed class PreparedBrepFaceQueries
{
    private readonly Brep _body;
    private readonly BrepFace _face;
    private readonly BrepVertexId[] _vertices;
    private readonly Lazy<FaceUvRegion> _region;

    internal PreparedBrepFaceQueries(Brep body, BrepFaceId id, BrepFace face, BrepVertexId[] vertices)
    {
        _body = body;
        _face = face;
        _vertices = vertices;
        _region = new(() => new(body, face, requireAuthoredTrims: true));
        Face = id;
    }

    /// <summary>Gets the bound face's ID in the original snapshot.</summary>
    public BrepFaceId Face { get; }

    /// <summary>Gets the stored face tolerance in model units.</summary>
    public double ZoneTolerance => _face.Tolerance;

    /// <summary>Classifies a UV position and identifies any matched edge or vertex of the bound face.</summary>
    /// <param name="parameters">The finite coordinates in the face's original chart.</param>
    /// <param name="sourceTolerance">A finite nonnegative model-space tolerance of the query point.</param>
    /// <returns>The location and any matched boundary ID in the original snapshot.</returns>
    /// <remarks>The source tolerance can enlarge the vertex test. The face tolerance determines
    /// the UV boundary test, and each edge uses its own tolerance for spatial coincidence.
    /// The first matching vertex in face-loop traversal order takes precedence.</remarks>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The source tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A required trim is missing or the classification cannot be resolved.</exception>
    public BrepFaceUvClassification ClassifyUv(Point2d parameters, double sourceTolerance = 0)
    {
        if (!parameters.IsFinite)
            throw new ArgumentException("Finite face parameters are required.", nameof(parameters));
        if (!(sourceTolerance >= 0 && double.IsFinite(sourceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(sourceTolerance));

        var surface = _face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        if (!domain.Contains(parameters, 1e-6 * (1 + double.Hypot(domain.Width, domain.Height))))
            return default;

        var (point, du, dv) = surface.EvaluateForTrim(parameters);
        var vertexTolerance = Math.Max(ZoneTolerance, sourceTolerance);
        foreach (var id in _vertices)
        {
            var vertex = _body.GetVertex(id);
            if (vertex.Point.OffsetFrom(point).Length <= Math.Max(vertexTolerance, vertex.Tolerance))
                return new(BrepFacePointLocation.Vertex, vertex: id);
        }

        if (_face.Loops.IsEmpty)
            return default;
        var lengthU = du.Length;
        var lengthV = dv.Length;
        var tolU = lengthU < 1e-12 ? domain.Width / 100 : ZoneTolerance / lengthU;
        var tolV = lengthV < 1e-12 ? domain.Height / 100 : ZoneTolerance / lengthV;
        var uvTolerance = Math.Max(1e-10, lengthU > lengthV ? tolU : tolV);
        var location = _region.Value.ClassifyPrepared(parameters, uvTolerance, OnSpatialEdge, out var trim);
        if (trim?.SingularVertex is { } pole)
            return new(BrepFacePointLocation.Vertex, vertex: pole);
        if (trim?.Edge is { } edge)
            return new(BrepFacePointLocation.Edge, edge: edge);
        return domain.Contains(parameters) && location == FaceUvRegion.UvLocation.Inside
            ? new(BrepFacePointLocation.Interior) : default;

        bool OnSpatialEdge(BrepTrim candidate)
        {
            if (candidate.Edge is not { } id)
                return false;
            var edge = _body.GetEdge(id);
            return BrepCurveGeometry.SolvePoint(edge, point,
                new(CurvePointQuery.Intersect, edge.Tolerance, SingleResult: true)).Length != 0;
        }
    }

    /// <summary>Creates a separate subdivision tree with each patch classified against the prepared face.</summary>
    /// <param name="options">The geometric subdivision controls.</param>
    /// <param name="domain">The active UV rectangle to subdivide, or null for the entire modeled support.</param>
    /// <param name="cancellationToken">Cancels subdivision or classification.</param>
    /// <returns>A tree whose patch classifications belong to this face's original chart.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The domain or a subdivision control is invalid.</exception>
    /// <exception cref="ArithmeticException">A required patch or trim cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public SpatialTree<SurfaceSubdivisionData> CreateSubdivisionTree(SurfaceSubdivisionOptions options = default,
        Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        var tree = _face.Surface.CreateSubdivisionTree(options, domain, cancellationToken);
        var region = _region.Value;
        foreach (var node in tree.Nodes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var data = node.Data!;
            data.Classification = region.ClassifyPatch(data.ParameterBounds);
            if (data.Classification != SurfaceNodeClassification.Outside)
                data.Face = _face;
        }
        return tree;
    }

    internal bool ContainsChartPoint(Point2d uv) => _region.Value.Contains(uv);
}

public sealed partial class Brep
{
    /// <summary>Prepares reusable queries against a face in this snapshot.</summary>
    /// <param name="face">The ID of the face whose authored trims and boundary topology will be used.</param>
    /// <returns>Queries bound to the selected face. Trim conversion is deferred until a query requires it.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    public PreparedBrepFaceQueries PrepareFaceQueries(BrepFaceId face)
    {
        var entity = RequireFaceForQuery(face);
        var vertices = new List<BrepVertexId>();
        var seen = new HashSet<BrepVertexId>();
        foreach (var id in entity.Loops)
        {
            var loop = GetLoop(id);
            var count = loop.Vertex.HasValue ? 1 : loop.TrimCount;
            for (var i = 0; i < count; i++)
                if (ReadFaceVertexUse(loop, i, entity.FirstSideIsReversed) is { } vertex && seen.Add(vertex))
                    vertices.Add(vertex);
        }
        return new(this, face, entity, vertices.ToArray());
    }
}
