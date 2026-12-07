// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's certified boundary reparameterization in eval/boundary_reparam.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A monotone UV curve on a surface boundary with a certified spatial lift error.</summary>
/// <param name="Parameters">The piecewise-linear UV curve in the spatial edge's parameter chart.</param>
/// <param name="MaximumGap">The certified upper bound on the distance from the edge to its lift.</param>
public sealed record CertifiedBoundaryParameterCurve(BSplineCurve2d Parameters, double MaximumGap);

public static partial class SurfaceParameterCurves
{
    /// <summary>Certifies a boundary parameter curve for an edge that follows one complete spline side at its own pace.</summary>
    /// <param name="surface">The surface carrying the boundary.</param>
    /// <param name="side">One side of the active surface rectangle.</param>
    /// <param name="edge">The polynomial spline edge.</param>
    /// <param name="interval">The active interval in the edge's own chart.</param>
    /// <param name="maximumGap">The finite positive tolerance on the lifted distance in model units.</param>
    /// <param name="parameterCurve">The certified UV map on success.</param>
    /// <param name="reversed">Whether the edge runs toward decreasing boundary parameters.</param>
    /// <param name="cancellationToken">Cancels projection and certification.</param>
    /// <returns>True when the edge follows the complete side with a monotone map and the certified gap meets the tolerance.</returns>
    public static bool TryCertifyBoundaryParameterCurve(BSplineSurface surface, SurfaceBoundarySides side, BSplineCurve edge,
        ParameterInterval interval, double maximumGap, [NotNullWhen(true)] out CertifiedBoundaryParameterCurve? parameterCurve,
        bool reversed = false, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(edge);
        if (!(maximumGap > 0 && double.IsFinite(maximumGap)))
            throw new ArgumentOutOfRangeException(nameof(maximumGap));
        if (!(interval.Length > 0 && double.IsFinite(interval.Length) && interval.Min >= edge.DomainStart &&
              interval.Max <= edge.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var (fixedU, fixedParameter) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, surface.DomainU.Start),
            SurfaceBoundarySides.MaximumU => (true, surface.DomainU.End),
            SurfaceBoundarySides.MinimumV => (false, surface.DomainV.Start),
            SurfaceBoundarySides.MaximumV => (false, surface.DomainV.End),
            _ => throw new ArgumentOutOfRangeException(nameof(side), "Select one surface boundary."),
        };
        cancellationToken.ThrowIfCancellationRequested();
        parameterCurve = null;
        if (!edge.Weights.IsEmpty)
            return false;
        try
        {
            var boundary = fixedU ? surface.CreateIsoCurveAtU(fixedParameter) : surface.CreateIsoCurveAtV(fixedParameter);
            if (!boundary.Weights.IsEmpty ||
                !TryReadBoundaryStations(edge, interval, boundary, maximumGap, reversed, cancellationToken, out var stations) ||
                !TryCertifyBoundaryStations(edge, boundary, stations, maximumGap, reversed, cancellationToken, out var gap))
                return false;
            var parameters = stations.Keys.ToArray();
            var points = stations.Values.Select(value => fixedU ? new Point2d(fixedParameter, value) : new Point2d(value, fixedParameter)).ToArray();
            double[] knots = [parameters[0], .. parameters, parameters[^1]];
            parameterCurve = new(new(1, points, knots), gap);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private const int MaximumBoundaryMapStations = 4096;

    private static bool TryReadBoundaryStations(BSplineCurve edge, ParameterInterval edgeInterval, BSplineCurve boundary,
        double maximumGap, bool reversed, CancellationToken cancellationToken, out SortedDictionary<double, double> stations)
    {
        var boundaryInterval = new ParameterInterval(boundary.DomainStart, boundary.DomainEnd);
        var first = reversed ? boundaryInterval.Max : boundaryInterval.Min;
        var last = reversed ? boundaryInterval.Min : boundaryInterval.Max;
        stations = new() { [edgeInterval.Min] = first, [edgeInterval.Max] = last };
        var previousKnot = boundaryInterval.Min;
        foreach (var knot in boundary.Knots)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (knot <= previousKnot || knot >= boundaryInterval.Max)
                continue;
            previousKnot = knot;
            var seed = double.Lerp(edgeInterval.Min, edgeInterval.Max, (knot - first) / (last - first));
            if (!TryProjectBoundaryStation(edge, edgeInterval, boundary.Evaluate(knot), seed, maximumGap, out var parameter) ||
                !(parameter > edgeInterval.Min && parameter < edgeInterval.Max) || stations.ContainsKey(parameter) ||
                stations.Count == MaximumBoundaryMapStations)
                return false;
            stations.Add(parameter, knot);
        }
        foreach (var knot in edge.Knots)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(knot > edgeInterval.Min && knot < edgeInterval.Max) || stations.ContainsKey(knot))
                continue;
            var seed = double.Lerp(first, last, (knot - edgeInterval.Min) / edgeInterval.Length);
            if (!TryProjectBoundaryStation(boundary, boundaryInterval, edge.Evaluate(knot), seed, maximumGap, out var value) ||
                stations.Count == MaximumBoundaryMapStations)
                return false;
            stations.Add(knot, value);
        }
        var previous = first;
        foreach (var value in stations.Values.Skip(1))
        {
            if (reversed ? value > previous : value < previous)
                return false;
            previous = value;
        }
        return true;
    }

    private static bool TryCertifyBoundaryStations(BSplineCurve edge, BSplineCurve boundary,
        SortedDictionary<double, double> stations, double maximumGap, bool reversed, CancellationToken cancellationToken,
        out double maximumCertifiedGap)
    {
        maximumCertifiedGap = 0;
        var pending = new Stack<(double EdgeStart, double EdgeEnd, double BoundaryStart, double BoundaryEnd)>();
        var nodes = stations.ToArray();
        for (var i = nodes.Length - 1; i > 0; i--)
            pending.Push((nodes[i - 1].Key, nodes[i].Key, nodes[i - 1].Value, nodes[i].Value));
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edgeInterval = new ParameterInterval(piece.EdgeStart, piece.EdgeEnd);
            var boundaryInterval = new ParameterInterval(piece.BoundaryStart, piece.BoundaryEnd);
            // A stationary span pairs the whole spatial interval with a singleton on the boundary.
            if (edge.TryBoundCorrespondenceGap(edgeInterval, boundary, boundaryInterval, out var bound,
                    reverseSecond: reversed, cancellationToken) && bound <= maximumGap)
            {
                maximumCertifiedGap = Math.Max(maximumCertifiedGap, bound);
                continue;
            }
            var parameter = double.Lerp(piece.EdgeStart, piece.EdgeEnd, .5);
            var seed = double.Lerp(piece.BoundaryStart, piece.BoundaryEnd, .5);
            if (boundaryInterval.Length == 0 || stations.Count == MaximumBoundaryMapStations ||
                !(parameter > piece.EdgeStart && parameter < piece.EdgeEnd) ||
                !TryProjectBoundaryStation(boundary, boundaryInterval, edge.Evaluate(parameter), seed, maximumGap, out var value) ||
                !(value > boundaryInterval.Min && value < boundaryInterval.Max))
                return false;
            stations.Add(parameter, value);
            pending.Push((parameter, piece.EdgeEnd, value, piece.BoundaryEnd));
            pending.Push((piece.EdgeStart, parameter, piece.BoundaryStart, value));
        }
        return true;
    }

    private static bool TryProjectBoundaryStation(BSplineCurve curve, ParameterInterval interval, Point3d point, double seed,
        double maximumGap, out double parameter)
    {
        parameter = default;
        if (curve.DropPoint(point, new(InitialParameter: seed), interval).Solution is not { } nearest ||
            !(nearest.Distance / 4 <= maximumGap))
            return false;
        parameter = nearest.Parameters.Min;
        return true;
    }
}
