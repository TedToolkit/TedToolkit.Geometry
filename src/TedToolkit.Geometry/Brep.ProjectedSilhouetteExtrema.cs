// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the projected silhouette branch of intersect/topology_solver/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>A projected distance extremum on a clipped face silhouette.</summary>
/// <param name="Start">The face point at the first silhouette parameter.</param>
/// <param name="End">The face point at the last silhouette parameter, or the same point for an isolated extremum.</param>
/// <param name="Distance">The projected distance from the target to <paramref name="Start"/>, in model units.</param>
/// <param name="IsRange">Whether the fitted silhouette has a continuous interval of solutions.</param>
public readonly record struct BrepProjectedSilhouetteExtremum(BrepFacePoint Start, BrepFacePoint End, double Distance,
    bool IsRange);

public sealed partial class Brep
{
    /// <summary>Finds closest or farthest projected points along the regular silhouettes inside a spline face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="target">The finite target in world coordinates.</param>
    /// <param name="projection">An orthogonal parallel projection with a unit normal.</param>
    /// <param name="options">The closest or farthest query, tolerance band, selection, and optional distance limit.
    /// Single selection keeps the first discovered result among exact ties.</param>
    /// <param name="silhouetteTolerance">The positive model-space fitting tolerance for the silhouette.</param>
    /// <param name="extrema">The results in discovery order. The array can be empty when the search succeeds.</param>
    /// <param name="cancellationToken">Cancels tracing and searching the silhouette segments.</param>
    /// <returns>True when the search can evaluate the supported silhouette geometry.</returns>
    /// <remarks>The search finds extrema on fitted silhouette curves. It lifts their UV parameters to the original
    /// surface and measures the reported distances there. For a certified whole-face maximum, use
    /// <see cref="TryFindFarthestProjectedPointOnFace(BrepFaceId, Point3d, PlaneProjection3d, double, out BrepFacePoint, out ParameterInterval, CancellationToken)"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryFindProjectedSilhouetteExtrema(BrepFaceId face, Point3d target, PlaneProjection3d projection,
        CurvePointSearchOptions options, double silhouetteTolerance, out BrepProjectedSilhouetteExtremum[] extrema,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        extrema = [];
        var entity = RequireFaceForQuery(face);
        var fitBand = options.DistanceTolerance + 2 * silhouetteTolerance;
        if (!IsProjectedFaceQueryValid(target, projection, options.DistanceTolerance) ||
            options.Query is not (CurvePointQuery.Closest or CurvePointQuery.Farthest) ||
            options.DistanceLimit is { } limit && (limit < 0 || !double.IsFinite(limit)) ||
            !(silhouetteTolerance > 0) || !double.IsFinite(fitBand))
            return false;
        if (!TryGetFaceSilhouetteCurves(face, projection, silhouetteTolerance, 20 * Math.PI / 180, out var segments, cancellationToken))
            return false;

        var fitOptions = options with { DistanceTolerance = fitBand, SingleResult = false, DistanceLimit = null };
        var metric = new BSplineCurve.PointQueryMetric(target, BSplineCurve.GetPointQueryNormal(projection));
        var farthest = options.Query == CurvePointQuery.Farthest;
        var candidates = new List<BrepProjectedSilhouetteExtremum>();
        var bestIndex = -1;
        try
        {
            foreach (var segment in segments)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = (BSplineCurve)segment.Curve;
                foreach (var solution in curve.SolveProjectedPoint(target, projection, fitOptions))
                {
                    var start = Lift(segment.Parameters, solution.Parameters.Min, solution.Side);
                    var distance = metric.Offset(start.Point).Length;
                    if (!double.IsFinite(distance))
                        return false;
                    if (!AnalyticCurvePointQueries.MeetsDistanceLimit(distance, options))
                        continue;
                    var end = solution.IsRange ? Lift(segment.Parameters, solution.Parameters.Max, SplineKnotSide.Left) : start;
                    if (bestIndex == -1 || (farthest ? distance > candidates[bestIndex].Distance : distance < candidates[bestIndex].Distance))
                        bestIndex = candidates.Count;
                    candidates.Add(new(start, end, distance, solution.IsRange));
                }
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }

        if (bestIndex < 0)
            return true;
        var best = candidates[bestIndex];
        extrema = options.SingleResult ? [best] :
            candidates.Where(result => Math.Abs(result.Distance - best.Distance) <= options.DistanceTolerance).ToArray();
        return true;

        BrepFacePoint Lift(ICurve2d parameters, double t, SplineKnotSide side)
        {
            var uv = parameters.Evaluate(t, side);
            return new(uv, entity.Surface.Evaluate(uv.X, uv.Y));
        }
    }
}
