// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts monotone, refit_family, refitted and inputs_on in nurbs/gordon.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static GordonNetworkSurface RefitCertifiedGordon(CertifiedNetworkFamily u, CertifiedNetworkFamily v,
        CertifiedNetworkSites network, GordonNetworkException initialGap, Point3d origin, double crossingTolerance,
        double tolerance, CancellationToken token, int[]? orderU, int[]? orderV)
    {
        var mapsU = GetRefitMaps(u.Compatible, network.U, network.CrossU, tolerance, initialGap);
        var mapsV = GetRefitMaps(v.Compatible, network.V, network.CrossV, tolerance, initialGap);
        var refitU = mapsU.Any(map => !map.IsIdentity);
        var refitV = mapsV.Any(map => !map.IsIdentity);
        var reached = double.PositiveInfinity;
        for (var subdivisions = 8; subdivisions <= 64; subdivisions *= 2)
        {
            token.ThrowIfCancellationRequested();
            var uSites = GetRefitSamples(network.U, subdivisions);
            var vSites = GetRefitSamples(network.V, subdivisions);
            var fitU = refitU ? RefitNetworkFamily(u.Compatible, mapsU, uSites, token, orderU, alongU: true) : u.Compatible;
            var fitV = refitV ? RefitNetworkFamily(v.Compatible, mapsV, vSites, token, orderV, alongU: false) : v.Compatible;
            var refit = ReadCertifiedCrossings(fitU, fitV, crossingTolerance, token);
            var localU = LocalNetworkCurves(fitU, origin);
            var localV = LocalNetworkCurves(fitV, origin);
            var grid = new Point3d[fitU.Length * fitV.Length];
            var gap = ReadCertifiedNetworkGrid(fitU, localU, localV, refit, tolerance, grid);
            if (gap is not null)
                throw gap;
            var surface = FitPreparedGordon(fitU, fitV, refit.U, refit.V, grid, new());
            reached = BoundNetworkIsocurves(surface, localU, localV, refit, origin, token);
            if (reached > tolerance)
                continue;
            var boundU = BoundOriginalFamily(u.Source, mapsU, uSites, surface, network.V, constantU: false, tolerance, token);
            var boundV = BoundOriginalFamily(v.Source, mapsV, vSites, surface, network.U, constantU: true, tolerance, token);
            reached = Math.Max(reached, Math.Max(boundU, boundV));
            if (reached <= tolerance)
                return new(surface, reached, [.. refit.U], [.. refit.V], true);
        }
        throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance,
            deviationBound: double.IsFinite(reached) ? reached : null);
    }

    private static GordonParameterMap[] GetRefitMaps(BSplineCurve[] curves, double[] common, double[][] crossings, double tolerance,
        GordonNetworkException initialGap)
    {
        var maps = new GordonParameterMap[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            var own = crossings[i].ToArray();
            if (curve.Evaluate(own[0]).OffsetFrom(curve.Evaluate(curve.DomainStart)).Length > tolerance ||
                curve.Evaluate(own[^1]).OffsetFrom(curve.Evaluate(curve.DomainEnd)).Length > tolerance)
                throw initialGap;
            (own[0], own[^1]) = (curve.DomainStart, curve.DomainEnd);
            RequireNetworkOrder(own);
            maps[i] = new(common, own);
        }
        return maps;
    }

    private static double[] GetRefitSamples(double[] crossings, int subdivisions)
    {
        var sites = new double[(crossings.Length - 1) * subdivisions + 1];
        for (var i = 0; i < crossings.Length - 1; i++)
            for (var j = 0; j < subdivisions; j++)
                sites[i * subdivisions + j] = crossings[i] + (crossings[i + 1] - crossings[i]) * (j / (double)subdivisions);
        sites[^1] = crossings[^1];
        return sites;
    }

    private static BSplineCurve[] RefitNetworkFamily(BSplineCurve[] family, GordonParameterMap[] maps, double[] sites,
        CancellationToken token, int[]? order, bool alongU)
    {
        var curves = new BSplineCurve[family.Length];
        var points = new Point3d[sites.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            for (var j = 0; j < points.Length; j++)
                points[j] = family[i].Evaluate(maps[i].Evaluate(sites[j]), SplineKnotSide.Left);
            curves[i] = FitNetworkSamples(points, sites, alongU, order?[i] ?? i, crossTangent: false,
                Math.Min(family[i].Degree, sites.Length - 1));
        }
        return curves;
    }

    private static double BoundOriginalFamily(BSplineCurve[] family, GordonParameterMap[] maps, double[] sites, BSplineSurface surface,
        double[] cross, bool constantU, double tolerance, CancellationToken token)
    {
        var bound = 0d;
        for (var i = 0; i < family.Length; i++)
        {
            var first = Node(sites[0], cross[i], maps[i]);
            for (var j = 1; j < sites.Length; j++)
            {
                token.ThrowIfCancellationRequested();
                var last = Node(sites[j], cross[i], maps[i]);
                var curve = family[i];
                if (!(last.Parameter > first.Parameter))
                    return double.PositiveInfinity;
                if (!BrepPrimitives.TryCertifyRailSpan(curve, surface, first, last, tolerance, token, out var proof) &&
                    !BrepPrimitives.TryBoundRailLift(curve, surface, first, last, token, out proof))
                    return double.PositiveInfinity;
                bound = Math.Max(bound, proof);
                first = last;
            }
        }
        return bound;

        BrepPrimitives.RailNode Node(double along, double across, GordonParameterMap map) =>
            new(map.Evaluate(along), constantU ? new(across, along) : new(along, across));
    }

    private sealed class GordonParameterMap
    {
        private readonly double[] _common;
        private readonly double[] _source;
        private readonly double[] _slopes;

        internal bool IsIdentity { get; }

        internal GordonParameterMap(double[] common, double[] source)
        {
            _common = common;
            _source = source;
            IsIdentity = common.AsSpan().SequenceEqual(source);
            _slopes = new double[common.Length];
            var widths = new double[common.Length - 1];
            var secants = new double[widths.Length];
            for (var i = 0; i < widths.Length; i++)
            {
                widths[i] = common[i + 1] - common[i];
                secants[i] = (source[i + 1] - source[i]) / widths[i];
            }
            _slopes[0] = secants[0];
            _slopes[^1] = secants[^1];
            for (var i = 1; i < _slopes.Length - 1; i++)
            {
                var (h0, h1) = (widths[i - 1], widths[i]);
                var (d0, d1) = (secants[i - 1], secants[i]);
                _slopes[i] = 3 * (h0 + h1) / ((2 * h1 + h0) / d0 + (h1 + 2 * h0) / d1);
            }
            if (_slopes.Any(slope => !double.IsFinite(slope)))
                throw new ArithmeticException("A Gordon parameter-map slope exceeds double precision.");
        }

        internal double Evaluate(double parameter)
        {
            if (IsIdentity)
                return parameter;
            var site = Array.BinarySearch(_common, parameter);
            if (site >= 0)
                return _source[site];
            var i = ~site - 1;
            var h = _common[i + 1] - _common[i];
            var s = (parameter - _common[i]) / h;
            var s2 = s * s;
            var s3 = s2 * s;
            var value = (2 * s3 - 3 * s2 + 1) * _source[i] + (s3 - 2 * s2 + s) * h * _slopes[i]
                + (-2 * s3 + 3 * s2) * _source[i + 1] + (s3 - s2) * h * _slopes[i + 1];
            return Math.Clamp(value, _source[i], _source[i + 1]);
        }
    }
}
