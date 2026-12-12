// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiFaceClassifyUV, SmApiFaceInternalPoint, and SmApiFaceClosestPoint in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The relationship of a UV parameter to a trimmed face.</summary>
public enum BrepFacePointLocation
{
    /// <summary>The parameter is outside the face, including within a hole.</summary>
    Outside,
    /// <summary>The parameter is in the face interior.</summary>
    Interior,
    /// <summary>The parameter matches a boundary edge.</summary>
    Edge,
    /// <summary>The parameter matches a boundary vertex.</summary>
    Vertex,
}

/// <summary>A UV classification and the matched boundary entity, when applicable.</summary>
public readonly record struct BrepFaceUvClassification
{
    internal BrepFaceUvClassification(BrepFacePointLocation location, BrepEdgeId? edge = null, BrepVertexId? vertex = null)
    {
        Location = location;
        Edge = edge;
        Vertex = vertex;
    }

    /// <summary>Gets the location of the input UV parameter.</summary>
    public BrepFacePointLocation Location { get; }
    /// <summary>Gets the boundary edge ID for an edge classification.</summary>
    public BrepEdgeId? Edge { get; }
    /// <summary>Gets the boundary vertex ID for a vertex classification.</summary>
    public BrepVertexId? Vertex { get; }
}

/// <summary>A point on a trimmed face and its supporting UV parameters.</summary>
/// <param name="SurfaceParameters">The U and V coordinates on the support surface.</param>
/// <param name="Point">The position in model space.</param>
public readonly record struct BrepFacePoint(Point2d SurfaceParameters, Point3d Point);

public sealed partial class Brep
{
    private const double FaceQueryTolerance = 1e-5;

    /// <summary>Classifies a parameter against a face's outer and inner trims.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="parameters">The finite UV coordinates on the face's support surface.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance used to recognize boundary entities.</param>
    /// <returns>Interior, outside, or the matched topological edge or vertex.</returns>
    /// <remarks>Vertex contacts take precedence over edge contacts. A chart seam is a boundary
    /// where a trim refers to a shared edge. UV outside the support bounds can only match nearby boundary entities.</remarks>
    /// <exception cref="ArgumentException">A UV coordinate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The face or its trim cannot be resolved at the available precision.</exception>
    public BrepFaceUvClassification ClassifyFaceUv(BrepFaceId face, Point2d parameters, double tolerance = FaceQueryTolerance)
    {
        var entity = RequireFaceForQuery(face);
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y))
            throw new ArgumentException("Finite face parameters are required.", nameof(parameters));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var surface = entity.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var domainTolerance = 1e-6 * (1 + double.Hypot(domain.Width, domain.Height));
        if (!domain.Contains(parameters, domainTolerance))
            return default;

        // Keep the input parameter when evaluating the first or last span just beyond the chart.
        var (point, du, dv) = surface.EvaluateForTrim(parameters);

        var boundary = GetFaceBoundary(entity);
        foreach (var vertex in boundary.Vertices)
            if (GetVertex(vertex).Point.OffsetFrom(point).Length <= tolerance)
                return new(BrepFacePointLocation.Vertex, vertex: vertex);

        var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance, SingleResult: true);
        foreach (var edge in boundary.Edges)
            if (BrepCurveGeometry.SolvePoint(GetEdge(edge), point, options).Length != 0)
                return new(BrepFacePointLocation.Edge, edge: edge);

        var region = new FaceUvRegion(this, entity);
        RecordNativeUvTrimPreparation(face, entity);
        var tolU = du.Length < 1e-12 ? domain.Width / 100 : tolerance / du.Length;
        var tolV = dv.Length < 1e-12 ? domain.Height / 100 : tolerance / dv.Length;
        if (region.FindBoundaryTrim(parameters, Math.Min(tolU, tolV)) is { } trim)
        {
            if (trim.SingularVertex is { } vertex)
                return new(BrepFacePointLocation.Vertex, vertex: vertex);
            if (trim.Edge is { } edge)
                return new(BrepFacePointLocation.Edge, edge: edge);
        }
        return domain.Contains(parameters) && region.IsInterior(parameters) ? new(BrepFacePointLocation.Interior) : default;
    }

    /// <summary>Finds a point strictly inside a trimmed face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The sampled support point and UV coordinates on success, or default.</param>
    /// <returns>Whether a strict interior sample was found.</returns>
    /// <remarks>The search scans constant V lines first, then constant U lines, using twenty sites per axis.
    /// The first interior interval of a sampled line supplies a point at 45 percent of its span.
    /// If those lines miss the interior, the scan repeats strictly within the outer trim's UV bounds.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The UV trim or surface cannot be resolved at the available precision.</exception>
    public bool TryGetFaceInteriorPoint(BrepFaceId face, out BrepFacePoint point) =>
        TryGetFaceInteriorPoint(face, out point, CancellationToken.None);

    /// <summary>Finds a point strictly inside a trimmed face, with cancellation support.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The sampled support point and UV coordinates on success, or default.</param>
    /// <param name="cancellationToken">Cancels before preparing the face or during the chart scan.</param>
    /// <returns>Whether a strict interior sample was found.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The UV trim or surface cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public bool TryGetFaceInteriorPoint(BrepFaceId face, out BrepFacePoint point, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var surface = entity.Surface;
        var region = new FaceUvRegion(this, entity);
        var domain = surface.ActiveSurfaceBounds;
        var found = Scan(domain, firstSite: 0, out var candidate) ||
            region.Domain != domain && Scan(region.Domain, firstSite: 1, out candidate);
        cancellationToken.ThrowIfCancellationRequested();
        point = candidate;
        return found;

        bool Scan(Bounds2d search, int firstSite, out BrepFacePoint sample)
        {
            for (var axis = 0; axis < 2; axis++)
            {
                var fixedU = axis == 1;
                var fixedRange = fixedU ? search.U : search.V;
                for (var i = 0; i < 20; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var coordinate = fixedRange.Evaluate((i + firstSite) / 21d);
                    if (region.FirstInteriorIsocurveSample(fixedU, coordinate, .45, search, cancellationToken) is not { } uv)
                        continue;
                    sample = new(uv, surface.Evaluate(uv.X, uv.Y));
                    return true;
                }
            }
            sample = default;
            return false;
        }
    }

    /// <summary>Finds the closest point belonging to a trimmed face or one of its boundary entities.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite position to project in model space.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for trim membership.</param>
    /// <returns>The nearest witness among the trimmed support, edges, and vertices of this face, or null when unresolved.</returns>
    /// <exception cref="ArgumentException">The query position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The witness cannot be resolved at the available precision.</exception>
    public BrepClosestPoint? ClosestPointOnFace(BrepFaceId face, Point3d point, double tolerance = FaceQueryTolerance)
    {
        var witnesses = SearchClosestPoints(point, tolerance, single: true, faceId: face);
        return witnesses.Length != 0 ? witnesses[0] : null;
    }

    private BrepFace RequireFaceForQuery(BrepFaceId face)
    {
        if ((uint)face.Index >= _faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        return GetFace(face);
    }

    private (BrepVertexId[] Vertices, BrepEdgeId[] Edges) GetFaceBoundary(BrepFace face)
    {
        var vertices = new HashSet<BrepVertexId>();
        var edges = new HashSet<BrepEdgeId>();
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            if (loop.Vertex is { } point)
                vertices.Add(point);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex is { } pole)
                    vertices.Add(pole);
                if (trim.Edge is not { } id || !edges.Add(id))
                    continue;
                var edge = GetEdge(id);
                if (edge.StartVertex is { } start)
                    vertices.Add(start);
                if (edge.EndVertex is { } end)
                    vertices.Add(end);
            }
        }
        return (vertices.OrderBy(vertex => vertex.Index).ToArray(), edges.OrderBy(edge => edge.Index).ToArray());
    }
}
