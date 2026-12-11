// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record ShortRibRail(BSplineCurve Carrier, ICurve3d OnAuthor, ICurve3d OnSupport);

    private static bool TryMakeShortRibRail(BSplineSurface author, double from, double to, double v,
        BSplineSurface support, Frame3d axis, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out ShortRibRail? rail)
    {
        rail = null;
        var unit = new ParameterInterval(0, 1);
        var uRange = new ParameterInterval(Math.Min(from, to), Math.Max(from, to));
        if (!(uRange.Length > 0 && author.ActiveSurfaceBounds.U.Contains(uRange.Min) && author.ActiveSurfaceBounds.U.Contains(uRange.Max)))
            return false;
        var exact = author.CreateIsoCurveAtV(v, uRange);
        if (from > to)
            exact = exact.Reverse();
        exact = exact.Reparameterize(unit);
        var onAuthor = new LineSegment3d(new(from, v, 0), new(to, v, 0)).ToBSplineCurve();
        if (AffineSurfaceChart.TryCreate(support, out var plane))
        {
            var controls = Array.ConvertAll(exact.ControlPoints.ToArray(), point =>
            {
                var uv = plane.ParametersOf(point);
                return new Point3d(uv.X, uv.Y, 0);
            });
            var onPlane = new BSplineCurve(exact.Degree, controls, exact.Knots, exact.Weights);
            if (!Bound(exact, onPlane, support, unit))
                return false;
            rail = new(exact, onAuthor, onPlane);
            return true;
        }
        if (support is not { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2 })
            return false;
        var original = support.ActiveSurfaceBounds;
        var near = support.Evaluate(original.U.Min, original.V.Min);
        var far = support.Evaluate(original.U.Min, original.V.Max);
        var rise = far.OffsetFrom(near).Dot(axis.ZAxis);
        if (Math.Abs(rise) <= tolerance)
            return false;
        var knots = support.KnotsU.ToArray().Distinct().ToArray();
        if (Drop(0) is not { } start || Drop(1) is not { } finish)
            return false;
        var partition = new SortedDictionary<double, (double? Owner, double? Support)> { [0] = (from, start.X), [1] = (to, finish.X) };
        foreach (var knot in author.KnotsU.ToArray().Distinct().Where(k => k > uRange.Min && k < uRange.Max))
            partition.Add((knot - from) / (to - from), (knot, null));
        foreach (var knot in knots.Where(k => k > Math.Min(start.X, finish.X) && k < Math.Max(start.X, finish.X)))
        {
            var a = 0d;
            var b = 1d;
            for (var i = 0; i < 54; i++)
            {
                var mid = double.Lerp(a, b, .5);
                if (Drop(mid) is not { } p)
                    return false;
                if ((p.X < knot) == (finish.X > start.X))
                    a = mid;
                else
                    b = mid;
            }
            var at = double.Lerp(a, b, .5);
            // Identical chart crossings, including the symmetry meridian, share a single endpoint.
            var nearby = partition.Keys.Where(t => Math.Abs(t - at) <= CertifiedGeometry.Gamma(64)).ToArray();
            if (nearby.Length == 1)
                partition[nearby[0]] = (partition[nearby[0]].Owner, knot);
            else if (nearby.Length != 0 || !partition.TryAdd(at, (null, knot)))
                return false;
        }
        var spans = partition.ToArray();
        List<double> breaks = [0];
        List<Point2d> uvControls = [];
        for (var i = 1; i < spans.Length; i++)
        {
            var left = spans[i - 1];
            var right = spans[i];
            var mid = double.Lerp(left.Key, right.Key, .5);
            if (Drop(mid) is not { } center)
                return false;
            var ownerMiddle = double.Lerp(from, to, mid);
            var authorKnots = author.KnotsU.ToArray();
            var authorDomain = new ParameterInterval(authorKnots.Last(k => k < ownerMiddle), authorKnots.First(k => k > ownerMiddle));
            var supportDomain = new ParameterInterval(knots.Last(k => k < center.X), knots.First(k => k > center.X));
            var restricted = support.Extract(new Bounds2d(supportDomain, original.V));
            var authorPiece = author.Extract(new Bounds2d(authorDomain, author.ActiveSurfaceBounds.V));
            if (!TryFitConicalTurnTrace(Sample, authorPiece, restricted, authorDomain, tolerance / 2, token, out var fitted))
                return false;
            var range = new ParameterInterval(left.Key, right.Key);
            var mapped = fitted.SecondTrim.Knots.ToArray().Select(range.Evaluate).ToArray();
            var piece = new BSplineCurve2d(3, fitted.SecondTrim.ControlPoints, mapped);
            if (!Bound(exact, piece, restricted, range))
                return false;
            uvControls.AddRange(piece.ControlPoints[(i == 1 ? 0 : 1)..]);
            breaks.AddRange(mapped.Distinct().Skip(1));

            ConicalTurnStation? Sample(double t)
            {
                var clock = double.Lerp(left.Key, right.Key, t);
                if (Drop(clock) is not { } p)
                    return null;
                var fixedPoint = t == 0 ? left.Value : t == 1 ? right.Value : (null, null);
                var ownerU = fixedPoint.Item1 ?? double.Lerp(from, to, clock);
                var supportU = fixedPoint.Item2 ?? p.X;
                return new(exact.Evaluate(clock), new(ownerU, v), new(supportU, p.Y));
            }
        }
        var onSupport = new BSplineCurve2d(3, uvControls.ToArray(), SurfaceIntersections.ClampedKnots(breaks, 3));
        rail = new(exact, onAuthor, onSupport);
        return true;

        Point2d? Drop(double at)
        {
            var point = exact.Evaluate(at);
            var p = point.OffsetFrom(axis.Origin);
            var h = point.OffsetFrom(near).Dot(axis.ZAxis) / rise;
            var w = original.V.Evaluate(h);
            if (!original.V.Contains(w))
                return null;
            var x = p.Dot(axis.XAxis);
            var y = p.Dot(axis.YAxis);
            for (var i = 1; i < knots.Length; i++)
            {
                var lo = knots[i - 1];
                var hi = knots[i];
                var a = Gap(lo);
                var b = Gap(hi);
                if (Math.Sign(a) == Math.Sign(b) && a != 0)
                    continue;
                var u = a == 0 ? lo : hi;
                if (a != 0 && b != 0)
                    for (var j = 0; j < 54; j++)
                    {
                        u = double.Lerp(lo, hi, .5);
                        var g = Gap(u);
                        if (g == 0 || u == lo || u == hi)
                            break;
                        if (Math.Sign(g) == Math.Sign(a))
                            lo = u;
                        else
                            hi = u;
                    }
                if (support.Evaluate(u, w).OffsetFrom(point).Length <= tolerance / 4)
                    return new(u, w);
            }
            return null;

            double Gap(double u)
            {
                var q = support.Evaluate(u, w).OffsetFrom(axis.Origin);
                return x * q.Dot(axis.YAxis) - y * q.Dot(axis.XAxis);
            }
        }

        bool Bound(BSplineCurve model, ICurve3d uv, BSplineSurface face, ParameterInterval span) =>
            CurveGapQueries.TryBoundLiftGapInDomain(model, uv, face, face.ActiveSurfaceBounds, span, tolerance,
                token, out var gap, usePolynomialPieces: true) && gap <= tolerance;
    }
}
