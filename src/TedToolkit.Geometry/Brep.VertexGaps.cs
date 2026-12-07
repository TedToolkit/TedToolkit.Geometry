// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts vertex endpoint and support gaps in topology/vertexuse.rs.

namespace TedToolkit.Geometry;

/// <summary>The edge and face gaps measured at an endpoint of an edge occurrence.</summary>
/// <param name="Vertex">The topological endpoint.</param>
/// <param name="VertexPoint">The stored vertex point.</param>
/// <param name="EdgeParameter">The original spatial curve parameter at this endpoint.</param>
/// <param name="EdgePoint">The evaluated spatial endpoint.</param>
/// <param name="FaceFoot">The projected point on the face support when available.</param>
public readonly record struct BrepEdgeUseVertexGap(BrepVertexId Vertex, Point3d VertexPoint,
    double EdgeParameter, Point3d EdgePoint, SurfacePointDrop? FaceFoot)
{
    /// <summary>Gets the gap between the vertex and spatial edge endpoint.</summary>
    public double EdgeDistance => EdgePoint.OffsetFrom(VertexPoint).Length;
}

public sealed partial class Brep
{
    /// <summary>Measures a vertex's separation from its edge endpoint and the incident face support.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="atEnd">Selects the occurrence's end when true and its start otherwise.</param>
    /// <returns>The available witnesses, or null when the selected edge endpoint has no vertex.</returns>
    /// <remarks>The face projection uses the support's active rectangle. An available UV trim gives
    /// the preferred chart location. The projection can be absent while the edge gap is available.</remarks>
    /// <exception cref="ArgumentException">The occurrence has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face or occurrence index is invalid.</exception>
    /// <exception cref="ArithmeticException">The spatial endpoint gap exceeds double precision.</exception>
    public BrepEdgeUseVertexGap? GetEdgeUseVertexGap(BrepEdgeUseReference edgeUse, bool atEnd = false)
    {
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, new(edgeUse.Face, false), 0);
        var atMinimum = atEnd == trim.IsReversed;
        var endpoint = atMinimum ? edge.StartVertex : edge.EndVertex;
        if (endpoint is not { } vertex)
            return null;

        var point = GetVertex(vertex).Point;
        var parameter = atMinimum ? edge.Interval.Min : edge.Interval.Max;
        var edgePoint = edge.Curve.Evaluate(parameter, atMinimum ? SplineKnotSide.Right : SplineKnotSide.Left);
        if (!double.IsFinite(edgePoint.OffsetFrom(point).Length))
            throw new ArithmeticException("The vertex-to-edge gap exceeds double precision.");

        var foot = TryProjectVertexToFace(face, point, trim, atEnd, out var projected)
            ? projected : (SurfacePointDrop?)null;
        return new(vertex, point, parameter, edgePoint, foot);
    }

    private bool TryProjectVertexToFace(BrepFace face, Point3d point, BrepTrim trim, bool atEnd, out SurfacePointDrop foot)
    {
        foot = default;
        if (face.ProceduralSweep is not null)
            return false;
        var support = face.Surface;
        if (face.Plane is { } plane)
            return plane.TryDropPoint(point, out foot, support.ActiveSurfaceBounds);

        Point2d? preferred = trim.ParameterCurve is null ? null : EvaluateParameterTrim(trim, atEnd ? 1 : 0);
        if (face.ProceduralBlend is { } blend)
            return TryReadBlendGapWitness(blend, point, preferred, Tolerance / 16, out foot);
        try
        {
            return support.TryDropPoint(point, out foot, preferredParameters: preferred);
        }
        catch (ArithmeticException)
        {
            // A near-coincident knot can exhaust the closest-point search even when the
            // supplied trim endpoint already provides a witness within coordinate roundoff.
            if (preferred is not { } uv || !TryReadRoundoffTrimFoot(support, point, uv, Tolerance / 16, out foot))
                throw;
            return true;
        }
    }

    private static bool TryReadRoundoffTrimFoot(BSplineSurface surface, Point3d point, Point2d uv, double tolerance,
        out SurfacePointDrop foot)
    {
        foot = default;
        if (!surface.ActiveSurfaceBounds.Contains(uv))
            return false;
        var position = surface.Evaluate(uv.X, uv.Y);
        var gap = position.OffsetFrom(point).Length;
        var scale = Math.Max(point.MaximumMagnitude, position.MaximumMagnitude);
        if (!(gap <= Math.Min(tolerance, CertifiedGeometry.Gamma(512) * scale)))
            return false;
        foot = new(uv, position, gap, false);
        return true;
    }
}
