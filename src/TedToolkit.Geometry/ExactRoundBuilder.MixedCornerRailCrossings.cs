// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed corner rail seeds and placement in SolidCore's blend/fillet_geom/p2.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Finds the crossing of a prepared round rail with the original side edge of a mixed corner.</summary>
    /// <param name="body">The original unrounded body.</param>
    /// <param name="roles">The mixed corner roles in that body.</param>
    /// <param name="rail">The bounded round rail on the side face.</param>
    /// <param name="offsetDistance">The finite positive offset of the round.</param>
    /// <param name="crossing">The witness on the rail and the original side edge, in that order.</param>
    /// <param name="cornerSectionParameter">An optional initial side-edge parameter from the section at the corner.</param>
    /// <param name="modelTolerance">The finite positive model-space gap tolerance.</param>
    /// <param name="cancellationToken">Cancels before intersection and during candidate selection.</param>
    /// <returns>True when an isolated crossing is found on the active side edge.</returns>
    /// <remarks>When several contacts exist, this selects the one closest in the original side-edge parameter
    /// to the supplied section seed or the radius-based seed measured from the corner. Coincidence is ambiguous.</remarks>
    /// <exception cref="ArgumentNullException">The body or rail is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The offset, seed, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryFindMixedCornerSideRailCrossing(Brep body, MixedCornerSideRoles roles, BSplineCurve rail,
        double offsetDistance, out SplineCurveIntersection crossing, double? cornerSectionParameter = null,
        double modelTolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(rail);
        if (!(offsetDistance > 0 && double.IsFinite(offsetDistance)))
            throw new ArgumentOutOfRangeException(nameof(offsetDistance));
        if (cornerSectionParameter is { } parameter && !double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(cornerSectionParameter));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        crossing = default;
        if (!TryReadMixedCornerFaces(body, roles, out _, out _))
            return false;

        var edge = body.GetEdge(roles.SideEdge);
        var domain = edge.Interval;
        if (cornerSectionParameter is { } hint && !domain.Contains(hint))
            throw new ArgumentOutOfRangeException(nameof(cornerSectionParameter));
        try
        {
            if (ReadMixedCornerEdgeSpline(edge) is not { } side)
                return false;
            var seed = cornerSectionParameter ?? GetSideSeed();
            var hits = rail.IntersectCurve(side, modelTolerance);
            return TrySelectMixedCornerCrossing(hits, hit => Math.Abs(hit.SecondParameter - seed),
                modelTolerance, cancellationToken, out crossing);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        double GetSideSeed()
        {
            var length = edge.Curve.ApproximateLength(segmentCount: 5, interval: domain);
            var fraction = length > offsetDistance / 2 ? Math.Min(1, offsetDistance / length) : .01;
            return domain.Evaluate(edge.StartVertex == roles.Vertex ? fraction : 1 - fraction);
        }
    }

    /// <summary>Finds the crossing of two prepared rails on the original face shared by a mixed corner's rounds.</summary>
    /// <param name="body">The original unrounded body.</param>
    /// <param name="roles">The mixed corner roles in that body.</param>
    /// <param name="crossingRail">The crossing round's bounded rail on the common face.</param>
    /// <param name="extendingRail">The extending round's bounded rail on the common face.</param>
    /// <param name="crossingOffset">The finite positive offset of the crossing round.</param>
    /// <param name="extendingOffset">The finite positive offset of the extending round.</param>
    /// <param name="crossing">The witness on the crossing and extending rails, in that order.</param>
    /// <param name="commonFaceSeed">An optional UV seed in the common face's chart.</param>
    /// <param name="modelTolerance">The finite positive model-space gap and support tolerance.</param>
    /// <param name="cancellationToken">Cancels preparation and candidate selection.</param>
    /// <returns>True when a seeded isolated crossing lies on the common support.</returns>
    /// <remarks>Without a supplied UV seed, the seed is the midpoint of the two source-edge trims, sampled
    /// at twice their offsets from the corner. When this exceeds either source span, the seed comes from the
    /// two osculating offset rails at the corner. The isolated crossing nearest the seed in the support chart is selected.</remarks>
    /// <exception cref="ArgumentNullException">The body or a rail is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An offset, seed, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryFindMixedCornerCommonRailCrossing(Brep body, MixedCornerSideRoles roles, BSplineCurve crossingRail,
        BSplineCurve extendingRail, double crossingOffset, double extendingOffset, out SplineCurveIntersection crossing,
        Point2d? commonFaceSeed = null, double modelTolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(crossingRail);
        ArgumentNullException.ThrowIfNull(extendingRail);
        if (!(crossingOffset > 0 && double.IsFinite(2 * crossingOffset)))
            throw new ArgumentOutOfRangeException(nameof(crossingOffset));
        if (!(extendingOffset > 0 && double.IsFinite(2 * extendingOffset)))
            throw new ArgumentOutOfRangeException(nameof(extendingOffset));
        if (commonFaceSeed is { IsFinite: false })
            throw new ArgumentOutOfRangeException(nameof(commonFaceSeed));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        crossing = default;
        if (!TryReadMixedCornerFaces(body, roles, out var sideFace, out var extendingFace) ||
            !TryReadSector(body, roles.CrossingRound, out var first) ||
            !TryReadSector(body, roles.ExtendingRound, out var second) ||
            !TryCommonFace(first, second, out var commonFace) || commonFace == sideFace || commonFace == extendingFace)
            return false;

        try
        {
            var surface = body.GetFace(commonFace).Surface;
            var seed = commonFaceSeed;
            if (seed is null)
            {
                if (!TrySample(first, crossingOffset, out var a, out var firstPast) ||
                    !TrySample(second, extendingOffset, out var b, out var secondPast))
                    return false;
                if (firstPast || secondPast)
                {
                    if (!TryPredictMixedCornerCrossing(body, roles.Vertex, commonFace, first, crossingOffset,
                        second, extendingOffset, out var predicted) || !surface.TryDropPoint(predicted, out var drop))
                        return false;
                    seed = drop.Parameters;
                }
                else
                    seed = new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));
            }

            var hits = crossingRail.IntersectCurve(extendingRail, modelTolerance);
            return TrySelectMixedCornerCrossing(hits, Rank, modelTolerance, cancellationToken, out crossing);

            double Rank(SplineCurveIntersection hit)
            {
                if (!surface.TryDropPoint(hit.FirstPoint, out var a) || !(a.Distance <= modelTolerance) ||
                    !surface.TryDropPoint(hit.SecondPoint, out var b) || !(b.Distance <= modelTolerance))
                    return double.PositiveInfinity;
                return Math.Max(a.Parameters.OffsetFrom(seed.Value).Length, b.Parameters.OffsetFrom(seed.Value).Length);
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool TrySample(MixedEdgeSector sector, double offset, out Point2d uv, out bool pastEnd)
        {
            uv = default;
            pastEnd = false;
            var edge = body.GetEdge(sector.Edge);
            var fromStart = edge.StartVertex == roles.Vertex;
            var distance = (fromStart ? 2 : -2) * offset;
            var start = fromStart ? edge.Interval.Min : edge.Interval.Max;
            double parameter;
            var radius = edge.Curve switch
            {
                Circle3d circle => circle.Radius,
                CircularArc3d arc => arc.Circle.Radius,
                _ => 0,
            };
            if (radius > 0)
            {
                parameter = start + distance / radius;
                pastEnd = !edge.Interval.Contains(parameter);
            }
            else if (ReadMixedCornerEdgeSpline(edge) is { } source)
                (parameter, pastEnd) = source.FindParameterAtArcLength(start, distance);
            else
                return false;
            if (pastEnd)
                return true;
            var trim = sector.First.Face == commonFace ? sector.FirstTrim : sector.SecondTrim;
            var fraction = Math.Clamp((parameter - edge.Interval.Min) / edge.Interval.Length, 0, 1);
            if (trim.ParameterCurve is null)
            {
                if (!body.GetFace(commonFace).Surface.TryDropPoint(edge.Curve.Evaluate(parameter), out var dropped) ||
                    !(dropped.Distance <= modelTolerance))
                    return false;
                uv = dropped.Parameters;
            }
            else
                uv = body.EvaluateParameterCurve(trim, trim.IsReversed ? 1 - fraction : fraction);
            return uv.IsFinite;
        }
    }

    private static BSplineCurve? ReadMixedCornerEdgeSpline(BrepEdge edge) => edge.Curve switch
    {
        LineSegment3d line => line.ToBSplineCurve(edge.Interval),
        Line3d line => new(1, [line.Evaluate(edge.Interval.Min), line.Evaluate(edge.Interval.Max)],
            [edge.Interval.Min, edge.Interval.Min, edge.Interval.Max, edge.Interval.Max]),
        _ => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval),
    };

    private static bool TrySelectMixedCornerCrossing(SplineCurveIntersections hits, Func<SplineCurveIntersection, double> rank,
        double tolerance, CancellationToken cancellationToken, out SplineCurveIntersection crossing)
    {
        cancellationToken.ThrowIfCancellationRequested();
        crossing = default;
        if (hits.LinearOverlaps.Length != 0 || hits.CurvedOverlaps.Length != 0)
            return false;

        var best = double.PositiveInfinity;
        foreach (var hit in hits.Points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(hit.Distance <= tolerance))
                continue;
            var score = rank(hit);
            if (!(score < best))
                continue;
            best = score;
            crossing = hit;
        }
        return double.IsFinite(best);
    }
}
