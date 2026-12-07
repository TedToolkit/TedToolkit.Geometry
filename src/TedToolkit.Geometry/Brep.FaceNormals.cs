// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the oriented face normal queries in SolidCore's query/api_queries.rs and the UV lookup
// from topology/edgeuse/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A point in an edge use's UV chart and the certified oriented face normal there.</summary>
/// <param name="SurfaceParameters">The boundary point's face coordinates.</param>
/// <param name="Normal">The normal in the specified face use's sense.</param>
public readonly record struct BrepEdgeUseFaceFrame(Point2d SurfaceParameters, CertifiedSurfaceNormal Normal);

public sealed partial class Brep
{
    /// <summary>Certifies the normal of a face's supporting surface at a UV position.</summary>
    /// <param name="faceUse">The face and the side that supplies the normal orientation.</param>
    /// <param name="parameters">The finite parameters in the support's own chart.</param>
    /// <param name="normal">The oriented unit normal and its error bound on success.</param>
    /// <returns>True when the support admits a regular normal certificate.</returns>
    /// <remarks>The query evaluates the support regardless of trim membership. It uses the authored
    /// plane where present and the left spline limits at an interior knot.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    public bool TryGetFaceNormalAtUv(BrepFaceUse faceUse, Point2d parameters, out CertifiedSurfaceNormal normal) =>
        TryCertifyFaceNormal(RequireFaceForQuery(faceUse.Face), faceUse.IsReversed, parameters, out normal);

    /// <summary>Finds surface coordinates where the supplied point lies on the trimmed face within tolerance.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite spatial point to locate.</param>
    /// <param name="tolerance">The finite positive distance tolerance in model units.</param>
    /// <param name="parameters">The coordinates of a matching witness on success.</param>
    /// <returns>True when a witness is within tolerance and belongs to the trimmed face.</returns>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometric search cannot be resolved in double precision.</exception>
    public bool TryGetFaceParametersAtPoint(BrepFaceId face, Point3d point, double tolerance, out Point2d parameters)
    {
        var entity = RequireFaceForQuery(face);
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        parameters = default;
        var surface = entity.Surface;
        if (!surface.TryDropPoint(point, out var drop, mode: SurfacePointDropMode.OnSurface, distanceTolerance: tolerance))
            return false;
        var region = new FaceUvRegion(this, entity);
        if (drop.Distance <= tolerance && region.Contains(drop.Parameters, tolerance, drop.Point))
        {
            parameters = drop.Parameters;
            return true;
        }
        if (!drop.HasMultipleSolutions)
            return false;

        // A periodic support can return an equally close site in a different part of the chart.
        var options = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, tolerance);
        foreach (var solution in surface.SolvePoint(point, options))
        {
            var uv = solution.Parameters.Min;
            if (solution.Distance <= tolerance && region.Contains(uv, tolerance, solution.Point))
            {
                parameters = uv;
                return true;
            }
        }
        return false;
    }

    /// <summary>Certifies the normal where a spatial point lies on the trimmed face.</summary>
    /// <param name="faceUse">The face ID and the normal orientation.</param>
    /// <param name="point">The finite spatial point to locate.</param>
    /// <param name="tolerance">The finite positive distance tolerance in model units.</param>
    /// <param name="normal">The oriented normal and its error bound on success.</param>
    /// <returns>True when a witness on the trimmed face admits a regular normal certificate.</returns>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometric search cannot be resolved in double precision.</exception>
    public bool TryGetFaceNormalAtPoint(BrepFaceUse faceUse, Point3d point, double tolerance, out CertifiedSurfaceNormal normal)
    {
        normal = default;
        return TryGetFaceParametersAtPoint(faceUse.Face, point, tolerance, out var parameters) &&
            TryGetFaceNormalAtUv(faceUse, parameters, out normal);
    }

    /// <summary>Certifies the normal at a parameter on a particular face boundary edge use.</summary>
    /// <param name="edgeUse">The occurrence of the spatial edge in the face's natural UV loops.</param>
    /// <param name="edgeParameter">The finite parameter in the edge's original spatial curve. Values outside its interval clamp to an endpoint.</param>
    /// <param name="faceUse">The same face with the orientation to use for the normal.</param>
    /// <param name="frame">The boundary UV position and the oriented normal certificate on success.</param>
    /// <returns>True when the edge use supplies a regular face normal.</returns>
    /// <remarks>Each occurrence retains its own pcurve, including both sides of a periodic seam.</remarks>
    /// <exception cref="ArgumentException">The edge use names another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or an ID is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public bool TryGetEdgeUseFaceFrame(BrepEdgeUseReference edgeUse, double edgeParameter, BrepFaceUse faceUse,
        out BrepEdgeUseFaceFrame frame)
    {
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, faceUse, edgeParameter);
        return TryReadEdgeUseFaceFrame(face, faceUse.IsReversed, trim.ParameterCurve, edge, edgeParameter, out frame);
    }

    private (BrepFace Face, BrepTrim Trim, BrepEdge Edge) RequireFaceEdgeUse(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse,
        double edgeParameter)
    {
        if (edgeUse.Face != faceUse.Face)
            throw new ArgumentException("The edge use must belong to the supplied face.", nameof(edgeUse));
        if (!double.IsFinite(edgeParameter))
            throw new ArgumentOutOfRangeException(nameof(edgeParameter));
        return RequireFaceEdgeUse(edgeUse);
    }

    private (BrepFace Face, BrepTrim Trim, BrepEdge Edge) RequireFaceEdgeUse(BrepEdgeUseReference edgeUse)
    {
        var face = RequireFaceForQuery(edgeUse.Face);
        if ((uint)edgeUse.LoopIndex >= face.Loops.Length)
            throw new ArgumentOutOfRangeException(nameof(edgeUse));
        var loop = GetLoop(face.Loops[edgeUse.LoopIndex]);
        if ((uint)edgeUse.TrimIndex >= loop.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(edgeUse));
        var trim = loop.GetTrim(edgeUse.TrimIndex);
        if (trim.Edge is not { } edge)
            throw new ArgumentException("The occurrence must use a spatial edge.", nameof(edgeUse));

        return (face, trim, GetEdge(edge));
    }

    /// <summary>Certifies the normal on a face at the midpoint of a bounding edge's parameter interval.</summary>
    /// <param name="faceUse">The face and the side that supplies the normal orientation.</param>
    /// <param name="edge">The ID of an edge that bounds the face.</param>
    /// <param name="frame">The UV witness and oriented normal certificate on success.</param>
    /// <returns>True when the first occurrence of the edge in natural loop order admits a regular normal certificate.</returns>
    /// <exception cref="ArgumentException">The edge does not bound the face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face or edge ID is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public bool TryGetFaceNormalAtEdge(BrepFaceUse faceUse, BrepEdgeId edge, out BrepEdgeUseFaceFrame frame)
    {
        var face = RequireFaceForQuery(faceUse.Face);
        var entity = RequireEdgeForQuery(edge);
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            for (var index = 0; index < loop.TrimCount; index++)
            {
                var trim = loop.GetTrim(index);
                if (trim.Edge == edge)
                    return TryReadEdgeUseFaceFrame(face, faceUse.IsReversed, trim.ParameterCurve, entity, entity.Interval.Midpoint, out frame);
            }
        }
        throw new ArgumentException("The edge does not bound the face.", nameof(edge));
    }

    private static bool TryReadEdgeUseFaceFrame(BrepFace face, bool reversed, ICurve3d curve, BrepEdge edge,
        double parameter, out BrepEdgeUseFaceFrame frame)
    {
        frame = default;
        var interval = edge.Interval;
        if (curve is null || !(interval.Length > 0 && double.IsFinite(interval.Length) && double.IsFinite(parameter)))
            return false;
        var at = interval.Clamp(parameter);
        // BrepEdgeUse stores its pcurve in the edge's intrinsic direction. The two curves can use
        // different units but share the same fraction of their modeled intervals.
        var uv = EvaluateUv(curve, (at - interval.Min) / interval.Length);
        if (!(double.IsFinite(uv.X) && double.IsFinite(uv.Y)))
            return false;
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        uv = new(domain.U.Clamp(uv.X), domain.V.Clamp(uv.Y));
        var certified = TryCertifyFaceNormal(face, reversed, uv, out var normal);
        if (edge.Tolerance > 0 && certified)
        {
            var point = edge.Curve.Evaluate(at, at == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            var support = face.Plane?.Evaluate(uv.X, uv.Y) ?? surface.Evaluate(uv.X, uv.Y);
            // Compare distance from the spatial edge point to the normal line, since a
            // tolerant edge can be offset from its support in the normal direction.
            var planarGap = point.OffsetFrom(support).Cross(normal.Direction).Length;
            if (planarGap >= 2 * edge.Tolerance &&
                surface.TryDropPoint(point, out var drop, preferredParameters: uv))
            {
                uv = drop.Parameters;
                certified = TryCertifyFaceNormal(face, reversed, uv, out normal);
            }
        }
        if (!certified)
            return false;
        frame = new(uv, normal);
        return true;
    }

    private static bool TryCertifyFaceNormal(BrepFace face, bool reversed, Point2d uv, out CertifiedSurfaceNormal normal)
    {
        normal = default;
        return face.ProceduralBlend is null &&
            ((ISurface3d?)face.Plane ?? face.Surface).TryGetCertifiedNormal(uv, out normal, reversed);
    }
}
