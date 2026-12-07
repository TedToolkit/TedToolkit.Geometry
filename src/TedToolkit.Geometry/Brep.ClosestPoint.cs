// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiBrepClosestPoint, SmApiBrepClosestPointAll, and the minimizing topology solver in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A closest-point witness on a face, edge, or vertex of a B-rep snapshot.</summary>
public readonly record struct BrepClosestPoint
{
    internal BrepClosestPoint(Point3d point, double distance, BrepVertexId? vertex = null,
        BrepEdgeId? edge = null, double? edgeParameter = null, SplineKnotSide? edgeSide = null,
        BrepFaceId? face = null, Point2d? surfaceParameters = null)
    {
        Point = point;
        Distance = distance;
        Vertex = vertex;
        Edge = edge;
        EdgeParameter = edgeParameter;
        EdgeSide = edgeSide;
        Face = face;
        SurfaceParameters = surfaceParameters;
    }

    /// <summary>Gets the witness position in model space.</summary>
    public Point3d Point { get; }
    /// <summary>Gets the Euclidean distance to the query point.</summary>
    public double Distance { get; }
    /// <summary>Gets the vertex ID for a vertex witness.</summary>
    public BrepVertexId? Vertex { get; }
    /// <summary>Gets the edge ID for an edge witness.</summary>
    public BrepEdgeId? Edge { get; }
    /// <summary>Gets the original spatial curve parameter for an edge witness.</summary>
    public double? EdgeParameter { get; }
    /// <summary>Gets the evaluation side at the edge parameter.</summary>
    public SplineKnotSide? EdgeSide { get; }
    /// <summary>Gets the face ID for a face witness.</summary>
    public BrepFaceId? Face { get; }
    /// <summary>Gets the support surface coordinates for a face witness.</summary>
    public Point2d? SurfaceParameters { get; }
}

public sealed partial class Brep
{
    /// <summary>Finds one closest boundary witness for a point.</summary>
    /// <param name="point">The finite query position.</param>
    /// <param name="tolerance">The nonnegative finite distance for early acceptance and trim membership, in model units.</param>
    /// <returns>The chosen witness, or null for a snapshot without boundary geometry.</returns>
    /// <remarks>A vertex within tolerance qualifies before edges. An edge within tolerance qualifies before faces.
    /// Outside that early-acceptance rule, the query minimizes distance and uses snapshot order for exact ties.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required distance or projection exceeds the available precision.</exception>
    public BrepClosestPoint? ClosestPointTo(Point3d point, double tolerance = 1e-5)
    {
        var results = SearchClosestPoints(point, tolerance, single: true);
        return results.Length == 0 ? null : results[0];
    }

    /// <summary>Finds all boundary witnesses within a distance band of the closest point.</summary>
    /// <param name="point">The finite query position.</param>
    /// <param name="tolerance">The nonnegative finite distance above the minimum and for trim membership, in model units.</param>
    /// <returns>The witnesses in increasing distance order, or an empty array for a snapshot without boundary geometry.</returns>
    /// <remarks>Coincident positions retain distinct topology IDs and parameter witnesses. Constant-distance parameter
    /// components contribute edge endpoints or face rectangle corners. A point within the tolerance of a UV trim can
    /// contribute a support witness in addition to a nearest edge witness.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required distance or projection exceeds the available precision.</exception>
    public BrepClosestPoint[] ClosestPointsTo(Point3d point, double tolerance = 1e-5) =>
        SearchClosestPoints(point, tolerance, single: false);

    private BrepClosestPoint[] SearchClosestPoints(Point3d point, double tolerance, bool single, BrepFaceId? faceId = null,
        double? trimMembershipTolerance = null)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite query point is required.", nameof(point));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        (BrepVertexId[] Vertices, BrepEdgeId[] Edges)? boundary =
            faceId is { } selected ? GetFaceBoundary(RequireFaceForQuery(selected)) : null;
        var candidates = new List<BrepClosestPoint>();
        var best = double.PositiveInfinity;
        var vertexCount = boundary?.Vertices.Length ?? _vertices.Length;
        for (var i = 0; i < vertexCount; i++)
        {
            var vertex = boundary?.Vertices[i] ?? new BrepVertexId(i);
            var position = GetVertex(vertex).Point;
            Add(new(position, DistanceTo(position), vertex: vertex));
        }
        if (single && !faceId.HasValue && best <= tolerance)
            return SelectResults();

        var edgeCount = boundary?.Edges.Length ?? _edges.Length;
        for (var i = 0; i < edgeCount; i++)
        {
            var id = boundary?.Edges[i] ?? new BrepEdgeId(i);
            var edge = GetEdge(id);
            var options = new CurvePointSearchOptions(CurvePointQuery.Closest, tolerance, DistanceLimit: CurrentLimit());
            foreach (var hit in BrepCurveGeometry.SolvePoint(edge, point, options))
            {
                Add(new(hit.Point, hit.Distance, edge: id, edgeParameter: hit.Parameters.Min, edgeSide: hit.Side));
                if (!hit.IsRange)
                    continue;
                var parameter = hit.Parameters.Max;
                var end = edge.Curve.Evaluate(parameter, SplineKnotSide.Left);
                Add(new(end, DistanceTo(end), edge: id, edgeParameter: parameter, edgeSide: SplineKnotSide.Left));
            }
        }
        if (single && !faceId.HasValue && best <= tolerance)
            return SelectResults();

        var faceLimit = faceId is { } scoped ? scoped.Index + 1 : _faces.Length;
        for (var i = faceId?.Index ?? 0; i < faceLimit; i++)
        {
            var face = _faces[i];
            var id = new BrepFaceId(i);
            var region = new FaceUvRegion(this, face);
            var options = new SurfacePointSearchOptions(SurfacePointQuery.Closest, tolerance, DistanceLimit: CurrentLimit());
            foreach (var hit in face.Surface.SolvePoint(point, options))
            {
                var bounds = hit.Parameters;
                AddFace(bounds.Min, hit.Point);
                if (bounds.Width > 0)
                    AddFace(new(bounds.Max.X, bounds.Min.Y));
                if (bounds.Height > 0)
                    AddFace(new(bounds.Min.X, bounds.Max.Y));
                if (bounds.Width > 0 && bounds.Height > 0)
                    AddFace(bounds.Max);
            }

            void AddFace(Point2d uv, Point3d? position = null)
            {
                var at = position ?? face.Surface.Evaluate(uv.X, uv.Y);
                if (region.Contains(uv, trimMembershipTolerance ?? tolerance, at))
                    Add(new(at, DistanceTo(at), face: id, surfaceParameters: uv));
            }
        }
        return SelectResults();

        double? CurrentLimit() => double.IsFinite(best) ? best : null;

        double DistanceTo(Point3d position)
        {
            var distance = position.OffsetFrom(point).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The boundary witness distance exceeds double precision.");
            return distance;
        }

        void Add(BrepClosestPoint witness)
        {
            if (witness.Distance - best > tolerance + Roundoff(best))
                return;
            candidates.Add(witness);
            best = Math.Min(best, witness.Distance);
        }

        BrepClosestPoint[] SelectResults()
        {
            var eligible = candidates.Where(witness => witness.Distance - best <= tolerance + Roundoff(best))
                .OrderBy(witness => witness.Distance);
            return single ? eligible.Take(1).ToArray() : eligible.ToArray();
        }

        static double Roundoff(double distance) => 32 * (double.BitIncrement(1) - 1) * Math.Max(1, distance);
    }
}
