// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p3.rs::evaluate_binormal_uv.

namespace TedToolkit.Geometry;

/// <summary>The oriented directions and location evaluated at a face boundary edge use.</summary>
/// <param name="Point">The evaluated position on the edge or at the step-off point.</param>
/// <param name="Tangent">The unnormalized spatial tangent in traversal direction, or the recovered direction at a stationary point.</param>
/// <param name="FaceNormal">The unit normal in the requested face sense.</param>
/// <param name="Binormal">The inward cross product of the face normal and edge tangent, unitized for evaluation at the edge.</param>
/// <param name="SurfaceParameters">The location in the UV chart of this occurrence.</param>
/// <param name="ParameterDirection">The binormal expressed in U and V units, when requested.</param>
public readonly record struct BrepEdgeUseBinormal(Point3d Point, Vector3d Tangent, Vector3d FaceNormal, Vector3d Binormal,
    Point2d SurfaceParameters, Vector2d? ParameterDirection);

public sealed partial class Brep
{
    private const double BinormalEffectiveZero = 1e-12;
    private const double StationaryTangentStep = 1e-6;

    /// <summary>Evaluates the tangent, face normal, and inward binormal of a directed edge occurrence.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural UV loop order.</param>
    /// <param name="edgeParameter">The finite spatial curve parameter. It is clamped to the modeled edge interval.</param>
    /// <param name="faceUse">The face and side determining traversal and normal orientation.</param>
    /// <param name="result">The boundary directions and their location on success.</param>
    /// <param name="includeParameterDirection">Whether a regular UV tangent basis must supply the binormal's coefficients.</param>
    /// <param name="projectWhenTrimMissing">Whether to project the edge point directly when the UV trim is absent.</param>
    /// <returns>True when the boundary point, oriented directions, and any requested UV coefficients can be determined.</returns>
    /// <remarks>Existing trims keep their occurrence-specific chart, including at a periodic seam. Missing trims can be
    /// recovered without changing the snapshot. On a procedural blend the definition supplies the normal and UV basis.
    /// At a stationary tangent the query checks the second derivative and nearby
    /// parameters. The tangent at an edge endpoint uses the limit from inside its modeled interval. If the cross product
    /// vanishes, nearby curve or surface samples can supply the directions while preserving the original point and UV.</remarks>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, occurrence index, or parameter is invalid.</exception>
    /// <exception cref="ArithmeticException">A required curve or surface evaluation exceeds double precision.</exception>
    public bool TryGetEdgeUseBinormal(BrepEdgeUseReference edgeUse, double edgeParameter, BrepFaceUse faceUse,
        out BrepEdgeUseBinormal result, bool includeParameterDirection = false, bool projectWhenTrimMissing = false)
    {
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, faceUse, edgeParameter);
        return TryGetEdgeUseBinormal(face, trim, edge, edgeParameter, faceUse.IsReversed, out result,
            includeParameterDirection, projectWhenTrimMissing);
    }

    internal bool TryGetEdgeUseBinormal(BrepFace face, BrepTrim trim, BrepEdge edge, double edgeParameter,
        bool reverseFace, out BrepEdgeUseBinormal result, bool includeParameterDirection = false, bool projectWhenTrimMissing = false)
    {
        result = default;
        var interval = edge.Interval;
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            return false;
        var parameter = interval.Clamp(edgeParameter);
        var jet = edge.Curve.EvaluateJet(parameter, parameter == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
        if (!TryReadBoundaryTangent(edge, parameter, jet, out var tangent) ||
            !TryLocateBinormalUv(face, trim, edge, parameter, jet.Position, projectWhenTrimMissing, out var uv))
            return false;

        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var stepU = domain.Width / 1000;
        var stepV = domain.Height / 1000;
        ReadOnlySpan<Point2d> sites = [uv, new(uv.X + stepU, uv.Y), new(uv.X - stepU, uv.Y),
            new(uv.X, uv.Y + stepV), new(uv.X, uv.Y - stepV)];
        var reverseTangent = trim.IsReversed != reverseFace;
        var directed = reverseTangent ? tangent.Scale(-1) : tangent;
        var step = interval.Length / 1000;
        Vector3d? lower = null;
        Vector3d? upper = null;
        foreach (var site in sites)
        {
            if (!domain.Contains(site) || !TryReadBinormalNormal(face, site, reverseFace, out var normal))
                continue;

            if (!TryUnitBinormal(normal, directed, out var binormal) &&
                !TryStep(parameter - step, normal, ref lower, out binormal) &&
                !TryStep(parameter + step, normal, ref upper, out binormal))
                continue;

            Vector2d? parameters = null;
            if (includeParameterDirection)
            {
                var (_, du, dv) = ReadBoundaryPartials(face, uv, SplineKnotSide.Right);
                if (!SurfaceParameterDirections.TryResolveParameterDirection(du, dv, binormal, out var direction))
                    return false;
                parameters = direction;
            }
            result = new(jet.Position, directed, normal, binormal, uv, parameters);
            return true;
        }
        return false;

        bool TryStep(double at, Vector3d normal, ref Vector3d? nearby, out Vector3d binormal)
        {
            binormal = default;
            if (!(interval.Min < at && at < interval.Max) || at == parameter)
                return false;
            nearby ??= edge.Curve.EvaluateJet(at, SplineKnotSide.Right).FirstDerivative;
            directed = reverseTangent ? nearby.Value.Scale(-1) : nearby.Value;
            return TryUnitBinormal(normal, directed, out binormal);
        }
    }

    private static bool TryReadBoundaryTangent(BrepEdge edge, double parameter, CurveDerivatives3d jet, out Vector3d tangent)
    {
        tangent = jet.FirstDerivative;
        if (tangent.Length >= BinormalEffectiveZero)
            return true;
        var interval = edge.Interval;
        var right = edge.Curve.EvaluateJet(parameter, SplineKnotSide.Right).SecondDerivative;
        var second = right.Length >= BinormalEffectiveZero ? right :
            edge.Curve.EvaluateJet(parameter, SplineKnotSide.Left).SecondDerivative;
        if (second.Length >= BinormalEffectiveZero)
        {
            tangent = parameter < interval.Midpoint ? second : second.Scale(-1);
            return true;
        }
        for (var i = 1; i <= 10; i++)
        {
            var offset = i * (i % 2 == 0 ? StationaryTangentStep : -StationaryTangentStep);
            var at = interval.Contains(parameter + offset) ? parameter + offset : parameter - offset;
            if (!interval.Contains(at))
                return false;
            tangent = edge.Curve.EvaluateJet(at, at == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right).FirstDerivative;
            if (tangent.Length >= BinormalEffectiveZero)
                return true;
        }
        return false;
    }

    private bool TryLocateBinormalUv(BrepFace face, BrepTrim trim, BrepEdge edge, double parameter, Point3d point,
        bool projectWhenTrimMissing, out Point2d uv)
    {
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var fraction = (parameter - edge.Interval.Min) / edge.Interval.Length;
        var reach = Math.Max(BinormalEffectiveZero, Math.Max(Tolerance, edge.Tolerance));
        Point2d? authored = null;
        if (trim.ParameterCurve is { } curve)
            authored = EvaluateUv(curve, fraction);
        else if (face.ProceduralBlend is null && !projectWhenTrimMissing && SurfaceParameterCurves.TryRecoverFittedEdge(surface,
                     new(edge.Curve, edge.Interval, trim.IsReversed), out var recovered, reach, domain))
        {
            var end = fraction == 1;
            authored = recovered.Evaluate(double.Lerp(recovered.DomainStart, recovered.DomainEnd, fraction),
                end ? SplineKnotSide.Left : SplineKnotSide.Right);
        }

        uv = default;
        if (authored is { } hint)
        {
            uv = new(domain.U.Clamp(hint.X), domain.V.Clamp(hint.Y));
            var allowedGap = 2 * edge.Tolerance;
            if (allowedGap == 0 || !TryReadBinormalNormal(face, uv, reversed: false, out var normal))
                return true;
            var supportPoint = face.ProceduralBlend?.Evaluate(uv.X, uv.Y, SplineKnotSide.Left) ??
                face.Plane?.Evaluate(uv.X, uv.Y) ?? surface.Evaluate(uv.X, uv.Y);
            if (point.OffsetFrom(supportPoint).Cross(normal).Length < allowedGap)
                return true;
            var found = face.ProceduralBlend is { } blend
                ? TryRefineProceduralFoot(blend, domain, point, uv, allowedGap, true, out var local)
                : surface.TryDropPointFromSeed(point, domain, uv, out local) && local.Distance <= allowedGap;
            if (found)
            {
                uv = local.Parameters;
                return true;
            }
        }

        var widenedReach = edge.Tolerance * 1000;
        if (TryProject(reach, out var drop) ||
            widenedReach > reach && double.IsFinite(widenedReach) && TryProject(widenedReach, out drop))
        {
            uv = drop.Parameters;
            return true;
        }
        return authored.HasValue;

        bool TryProject(double tolerance, out SurfacePointDrop drop)
        {
            if (face.ProceduralBlend is not { } blend)
                return surface.TryDropPoint(point, out drop, mode: SurfacePointDropMode.OnSurface,
                    distanceTolerance: tolerance, preferredParameters: authored);

            // The certified form supplies an initial guess. The definition decides whether it reaches the edge.
            var seedReach = Math.Min(double.MaxValue, tolerance + blend.FormDeviationBound);
            drop = default;
            return surface.TryDropPoint(point, out var seed, domain, SurfacePointDropMode.OnSurface, seedReach, authored) &&
                TryRefineProceduralFoot(blend, domain, point, seed.Parameters, tolerance, true, out drop);
        }
    }

    private static bool TryReadBinormalNormal(BrepFace face, Point2d uv, bool reversed, out Vector3d direction)
    {
        const SplineKnotSide left = SplineKnotSide.Left;
        direction = default;
        if (face.ProceduralBlend is { } blend)
        {
            var (_, u, v) = blend.EvaluateWithDerivatives(uv.X, uv.Y, left);
            if (!TryNormalizeProceduralNormal(u, v, out direction))
                return false;
        }
        else if (face.Plane is { } plane)
        {
            if (!plane.TryGetCertifiedNormal(uv, out var normal, reversed))
                return false;
            direction = normal.Direction;
            return true;
        }
        else if (!face.Surface.TryEvaluateNormal(uv.X, uv.Y, out direction, left, left))
            return false;
        if (reversed)
            direction = direction.Scale(-1);
        return true;
    }

    private static (Point3d Point, Vector3d Du, Vector3d Dv) ReadBoundaryPartials(BrepFace face, Point2d uv,
        SplineKnotSide side) => face.ProceduralBlend?.EvaluateWithDerivatives(uv.X, uv.Y, side) ??
        face.Plane?.EvaluateWithDerivatives(uv.X, uv.Y) ?? face.Surface.EvaluateWithDerivatives(uv.X, uv.Y, side, side);

    private static bool TryNormalizeProceduralNormal(Vector3d u, Vector3d v, out Vector3d normal)
    {
        normal = default;
        return u.TryNormalizeDirection(out var unitU) && v.TryNormalizeDirection(out var unitV) &&
            unitU.Cross(unitV).TryNormalizeDirection(out normal);
    }

    private static bool TryRefineProceduralFoot(ProceduralBlendSurface3d blend, Bounds2d domain, Point3d target,
        Point2d parameters, double tolerance, bool requireOnSurface, out SurfacePointDrop drop,
        CancellationToken cancellationToken = default)
    {
        drop = default;
        const int maximumIterations = 32;
        const int maximumBacktracks = 12;
        const double normalAccuracy = 4e-12;
        cancellationToken.ThrowIfCancellationRequested();
        var position = blend.Evaluate(parameters.X, parameters.Y, SplineKnotSide.Left);
        for (var iteration = 0; iteration < maximumIterations; iteration++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var displacement = target.OffsetFrom(position);
            var distance = displacement.Length;
            if (!double.IsFinite(distance))
                return false;
            var (_, u, v) = blend.EvaluateWithDerivatives(parameters.X, parameters.Y, SplineKnotSide.Left);
            var found = requireOnSurface ? distance <= tolerance :
                TryNormalizeProceduralNormal(u, v, out var normal) &&
                    displacement.Cross(normal).Length <= normalAccuracy * Math.Max(1, distance);
            if (found)
            {
                drop = new(parameters, position, distance, false);
                return true;
            }
            if (!SurfaceParameterDirections.TryResolveParameterDirection(u, v, displacement, out var step))
                return false;

            // Backtrack the tangent-plane correction against the distance to the definition.
            var advanced = false;
            for (var backtrack = 0; backtrack < maximumBacktracks; backtrack++)
            {
                var scale = Math.ScaleB(1, -backtrack);
                Point2d next = new(domain.U.Clamp(parameters.X + step.X * scale),
                    domain.V.Clamp(parameters.Y + step.Y * scale));
                if (next == parameters)
                    continue;
                var candidate = blend.Evaluate(next.X, next.Y, SplineKnotSide.Left);
                if (!(target.OffsetFrom(candidate).Length < distance))
                    continue;
                parameters = next;
                position = candidate;
                advanced = true;
                break;
            }
            if (!advanced)
                return false;
        }
        return false;
    }

    private static bool TryUnitBinormal(Vector3d normal, Vector3d tangent, out Vector3d binormal)
    {
        binormal = default;
        if (!tangent.TryGetLengthAndDirection(out var speed, out var unit))
            return false;
        var cross = normal.Cross(unit);
        return cross.Length * speed > BinormalEffectiveZero && cross.TryNormalizeDirection(out binormal);
    }
}
