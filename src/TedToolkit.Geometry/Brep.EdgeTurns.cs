// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/edge_turn.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Evaluates the one-sided curve derivative pointing from an edge end into the edge.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="atStart">True to use the interval minimum, or false to use the maximum.</param>
    /// <returns>The signed derivative in the curve's original parameter units.</returns>
    /// <remarks>The derivative uses the span inside the edge. An explicit end also selects a side of a closed edge.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve derivative cannot be represented in double precision.</exception>
    public Vector3d GetEdgeLeavingDerivative(BrepEdgeId edge, bool atStart)
    {
        var derivative = EvaluateEdgeLeavingDerivative(RequireEdgeForQuery(edge), atStart);
        if (!derivative.IsFinite)
            throw new ArithmeticException("The edge derivative cannot be represented in double precision.");
        return derivative;
    }

    /// <summary>Gets the unit direction in which an edge leaves a topological endpoint.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="vertex">The endpoint vertex ID.</param>
    /// <param name="direction">The direction on success or the zero vector.</param>
    /// <returns>True when the vertex identifies one end and the inward derivative has length at least 1e-12.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An ID is invalid.</exception>
    /// <exception cref="ArgumentException">The vertex is unrelated to an edge with distinct endpoints.</exception>
    /// <exception cref="ArithmeticException">The curve derivative cannot be represented in double precision.</exception>
    public bool TryGetEdgeLeavingDirection(BrepEdgeId edge, BrepVertexId vertex, out Vector3d direction)
    {
        var entity = RequireEdgeForQuery(edge);
        direction = default;
        return ReadEdgeEnd(entity, vertex) is { } atStart &&
            TryNormalizeLeaving(entity, atStart, out direction);
    }

    /// <summary>Measures the angle from arrival on one edge to departure on the next at a shared vertex.</summary>
    /// <param name="incoming">The edge used to approach the vertex.</param>
    /// <param name="outgoing">The edge used to leave the vertex.</param>
    /// <param name="vertex">The shared endpoint vertex ID.</param>
    /// <param name="radians">The turn in [0, π] on success or zero.</param>
    /// <returns>True when both edge directions are defined. Straight continuation gives zero.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An ID is invalid.</exception>
    /// <exception cref="ArgumentException">The vertex is unrelated to an edge with distinct endpoints.</exception>
    /// <exception cref="ArithmeticException">A curve derivative cannot be represented in double precision.</exception>
    public bool TryGetEdgeTurn(BrepEdgeId incoming, BrepEdgeId outgoing, BrepVertexId vertex, out double radians)
    {
        radians = 0;
        var hasArrival = TryGetEdgeLeavingDirection(incoming, vertex, out var arrival);
        var hasDeparture = TryGetEdgeLeavingDirection(outgoing, vertex, out var departure);
        if (!hasArrival || !hasDeparture)
            return false;
        radians = Math.Atan2(arrival.Cross(departure).Length, -arrival.Dot(departure));
        return true;
    }

    /// <summary>Determines convexity at one end of an edge between two material-side faces.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="vertex">The endpoint vertex ID.</param>
    /// <param name="smoothAngleRadians">The angle below which the faces count as smooth, in (0, π/2).</param>
    /// <returns>True for a convex corner, false for a concave corner, or null if the corner is smooth or undecidable.</returns>
    /// <remarks>Encloses the face normals over the endpoint trim parameters and uses the material boundary's trim directions.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID or the smooth angle is invalid.</exception>
    /// <exception cref="ArgumentException">The vertex is unrelated to an edge with distinct endpoints.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public bool? GetEdgeConvexityAtVertex(BrepEdgeId edge, BrepVertexId vertex, double smoothAngleRadians)
    {
        if (!(smoothAngleRadians > 0 && smoothAngleRadians < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(smoothAngleRadians));
        var entity = RequireEdgeForQuery(edge);
        var atStart = ReadEdgeEnd(entity, vertex);
        var uses = GetRadialEdgeUses(edge);
        if (!atStart.HasValue || uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !TryReadRadialFaceSides(uses[0].Face, uses[1].Face, out var first, out var second, requireMaterial: true) ||
            !TryNormalizeLeaving(entity, atStart.Value, out var leaving))
            return null;

        if (!TryEncloseEdgeEndNormal(uses[0], first.IsReversed, atStart.Value, entity.Tolerance, out var a) ||
            !TryEncloseEdgeEndNormal(uses[1], second.IsReversed, atStart.Value, entity.Tolerance, out var b))
            return null;

        var dot = a.Dot(b);
        const double tangentRoundoff = 1 + 8 * 1.1102230246251565e-16;
        var limit = (dot * Math.Tan(smoothAngleRadians) * tangentRoundoff).High;
        if (dot.High > 0 && a.Cross(b).Length().Low <= limit)
            return null;

        // The binormal into the second face follows its oriented loop, in increasing parameter
        // order only when its trim is forward on that side of the face.
        var reverseTangent = !atStart.Value ^ uses[1].IsUpper ^ second.IsReversed;
        var tangent = reverseTangent ? leaving.Scale(-1) : leaving;
        var side = b.Cross(new(tangent)).Dot(a);
        return side.Low > 0 ? true : side.High < 0 ? false : null;
    }

    private bool? ReadEdgeEnd(BrepEdge edge, BrepVertexId vertex)
    {
        if ((uint)vertex.Index >= _vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if (edge.StartVertex == edge.EndVertex)
            return null;
        if (edge.StartVertex == vertex)
            return true;
        if (edge.EndVertex == vertex)
            return false;
        throw new ArgumentException("The vertex must be an endpoint of the edge.", nameof(vertex));
    }

    internal static Vector3d EvaluateEdgeLeavingDerivative(BrepEdge edge, bool atStart)
    {
        var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        var derivative = edge.Curve.EvaluateJet(parameter, side).FirstDerivative;
        return atStart ? derivative : derivative.Scale(-1);
    }

    private static bool TryNormalizeLeaving(BrepEdge edge, bool atStart, out Vector3d direction)
    {
        direction = default;
        var derivative = EvaluateEdgeLeavingDerivative(edge, atStart);
        return derivative.Length >= 1e-12 && derivative.TryNormalizeDirection(out direction);
    }

    private bool TryEncloseEdgeEndNormal(BrepEdgeUseReference use, bool reversed, bool atStart, double tolerance,
        out RoundedVector3d normal)
    {
        normal = default;
        var face = GetFace(use.Face);
        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        if (trim is null)
            return false;
        var t = atStart ? trim.DomainStart : trim.DomainEnd;
        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        if (!CertifiedCurveSegments.TryGetPoint(trim, t, side, out var uv))
            return false;
        if (face.ProceduralBlend is null && face.Plane is { } plane)
            return SurfaceCertification.TryEncloseNormal(plane, uv.X, uv.Y, reversed, out normal);
        if (SurfaceCertification.CertifyChartClamp(face.Surface, uv.X, uv.Y, tolerance, out var u, out var v) !=
            SplineChartClamp.WithinTolerance)
            return false;
        if (face.ProceduralBlend is not { } blend)
            return SurfaceCertification.TryEncloseNormal(face.Surface, u, v, reversed, out normal);
        var certificate = BlendDefinitionCertificate.TryCreate(blend);
        if (certificate is null || !certificate.TryRead(u, v, 1, out var partials))
            return false;
        normal = partials.Direction(reversed);
        var length = normal.Length();
        if (!(length.Low > 0))
            return false;
        normal /= length;
        return normal.IsFinite;
    }
}
