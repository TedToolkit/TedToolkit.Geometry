// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiEdgeClassifyParameter, SmApiEdgeClosestPoint, and SmApiEdgeTangent in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The relationship of a curve parameter to a trimmed edge.</summary>
public enum BrepEdgeParameterLocation
{
    /// <summary>The parameter is outside the trimmed edge.</summary>
    Outside,
    /// <summary>The parameter lies on the trimmed edge.</summary>
    Edge,
    /// <summary>The evaluated point lies in an endpoint vertex's tolerance zone.</summary>
    Vertex,
}

/// <summary>An edge parameter classification and its matched endpoint, when applicable.</summary>
public readonly record struct BrepEdgeParameterClassification
{
    internal BrepEdgeParameterClassification(BrepEdgeParameterLocation location, BrepVertexId? vertex = null)
    {
        Location = location;
        Vertex = vertex;
    }

    /// <summary>Gets the parameter's relationship to the edge.</summary>
    public BrepEdgeParameterLocation Location { get; }

    /// <summary>Gets the matching endpoint vertex for a vertex classification.</summary>
    public BrepVertexId? Vertex { get; }
}

public sealed partial class Brep
{
    /// <summary>Classifies an original curve parameter against an edge's vertices and trimmed interval.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="parameter">The finite parameter in the curve's original units.</param>
    /// <param name="tolerance">The finite nonnegative model-space radius for endpoint matching.</param>
    /// <returns>The matching endpoint, edge membership, or outside.</returns>
    /// <remarks>Endpoint matching precedes interval membership, including just outside a trimmed interval.
    /// The start vertex takes precedence. Zero tolerance matches an exactly coincident endpoint.
    /// Linear supports extend continuously. Periodic conics include the modeled edge interval in their
    /// evaluation range. Nonlinear supports clamp evaluation to the available range.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, parameter, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve point cannot be represented in double precision.</exception>
    public BrepEdgeParameterClassification ClassifyEdgeParameter(BrepEdgeId edge, double parameter, double tolerance = 1e-5)
    {
        var entity = RequireEdgeForQuery(edge);
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (entity.StartVertex.HasValue || entity.EndVertex.HasValue)
        {
            var point = entity.Curve.Evaluate(EdgeEvaluationParameter(entity, parameter));
            if (!point.IsFinite)
                throw new ArithmeticException("The edge point cannot be represented in double precision.");
            if (entity.StartVertex is { } start && Matches(start))
                return new(BrepEdgeParameterLocation.Vertex, start);
            if (entity.EndVertex is { } end && Matches(end))
                return new(BrepEdgeParameterLocation.Vertex, end);

            bool Matches(BrepVertexId vertex)
            {
                var distance = GetVertex(vertex).Point.OffsetFrom(point).Length;
                return distance == 0 || distance < tolerance;
            }
        }

        return entity.Interval.Contains(parameter) ? new(BrepEdgeParameterLocation.Edge) : default;
    }

    /// <summary>Finds a spatial point minimizing the distance to the closed interval of an edge.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="point">The finite point to project in model space.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for resolving equivalent extrema.</param>
    /// <returns>An edge witness with its original parameter, or null when no solution is resolved.</returns>
    /// <remarks>An endpoint result retains the edge and its parameter. Equal distances select the lowest parameter.</remarks>
    /// <exception cref="ArgumentException">The query position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A projection cannot be resolved at the available precision.</exception>
    public BrepClosestPoint? ClosestPointOnEdge(BrepEdgeId edge, Point3d point, double tolerance = 1e-5)
    {
        var entity = RequireEdgeForQuery(edge);
        var hits = BrepCurveGeometry.SolvePoint(entity, point, new(CurvePointQuery.Closest, tolerance, SingleResult: true));
        if (hits.Length == 0)
            return null;
        var hit = hits[0];
        return new(hit.Point, hit.Distance, edge: edge, edgeParameter: hit.Parameters.Min, edgeSide: hit.Side);
    }

    /// <summary>Checks whether a vertex lies within the combined vertex and edge tolerances.</summary>
    /// <param name="vertex">The vertex to project.</param>
    /// <param name="edge">The modeled edge interval to test.</param>
    /// <returns>True if the minimum distance within the edge's interval meets the combined tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An identifier is outside this snapshot.</exception>
    /// <exception cref="ArithmeticException">The curve projection cannot be represented.</exception>
    public bool IsVertexOnEdge(BrepVertexId vertex, BrepEdgeId edge)
    {
        var source = GetVertex(vertex);
        var target = RequireEdgeForQuery(edge);
        return ClosestPointOnEdge(edge, source.Point, target.Tolerance) is { } closest &&
            closest.Distance <= source.Tolerance + target.Tolerance;
    }

    /// <summary>Gets the unit tangent in the underlying curve's increasing parameter direction.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="parameter">A finite curve parameter, which can lie outside the trimmed edge interval.</param>
    /// <param name="tangent">The unit direction on success, or the zero vector.</param>
    /// <returns>True for a defined tangent direction.</returns>
    /// <remarks>At an interior knot the right derivative is used. Linear supports extend continuously.
    /// Periodic conics include the modeled edge interval in their evaluation range.
    /// Nonlinear supports clamp evaluation to the available range.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or parameter is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve derivative cannot be represented in double precision.</exception>
    public bool TryGetEdgeTangent(BrepEdgeId edge, double parameter, out Vector3d tangent)
    {
        var entity = RequireEdgeForQuery(edge);
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));

        var derivative = entity.Curve.EvaluateJet(EdgeEvaluationParameter(entity, parameter), SplineKnotSide.Right).FirstDerivative;
        tangent = default;
        return derivative.Length >= 1e-12 && derivative.TryNormalizeDirection(out tangent);
    }

    private BrepEdge RequireEdgeForQuery(BrepEdgeId edge)
    {
        if ((uint)edge.Index >= _edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        return _edges[edge.Index];
    }

    private static double EdgeEvaluationParameter(BrepEdge edge, double parameter) => edge.Curve switch
    {
        Line3d or LineSegment3d => parameter,
        Circle3d or Ellipse3d => Math.Clamp(parameter, Math.Min(edge.Curve.DomainStart, edge.Interval.Min),
            Math.Max(edge.Curve.DomainEnd, edge.Interval.Max)),
        _ => Math.Clamp(parameter, edge.Curve.DomainStart, edge.Curve.DomainEnd),
    };
}
