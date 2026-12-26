// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ssi/src/patches/bspline_coincide.rs and surface/bspline_coincide/exact_verify.rs.

using System.Diagnostics.CodeAnalysis;
using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal readonly record struct PreparedExactCoincidence(BooleanSplineAffineMap Map, byte CollapsedEdges, byte CancelledSeamEdges);

    // The complete working rectangle must be proved on both original sources. A rounded restricted
    // Cartesian net, even when identical to the other chart, is not the authoritative coincidence input.
    internal static PreparedExactCoincidence? CertifyPreparedExactCoincidence(PreparedSplineIntersectionPatch first,
        PreparedSplineIntersectionPatch second, CancellationToken cancellationToken = default) =>
        CertifyPreparedExactCoincidence(first, second, out _, cancellationToken);

    internal static PreparedExactCoincidence? CertifyPreparedExactCoincidence(PreparedSplineIntersectionPatch first,
        PreparedSplineIntersectionPatch second, out int pointRejections, CancellationToken cancellationToken = default)
    {
        pointRejections = 0;
        cancellationToken.ThrowIfCancellationRequested();
        if (first.Surface.HasInteriorBreaks || second.Surface.HasInteriorBreaks ||
            !SupportsOriginal(first) || !SupportsOriginal(second))
            return null;
        try
        {
            var left = new PreparedSourceChart(first, default, cancellationToken);
            var nativeRight = new PreparedSourceChart(second, default, cancellationToken);
            var work = CountPieces(left) + CountPieces(nativeRight);
            if (work > BooleanSplineCoincidenceWork)
                return null;
            var probe = left.HasDenseKnots || nativeRight.HasDenseKnots;
            foreach (var map in CandidateMaps(null))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var right = new PreparedSourceChart(second, map, cancellationToken);
                if (probe && left.HasPointMismatch(right, cancellationToken))
                {
                    pointRejections++;
                    continue;
                }
                var u = CommonBreaks(left.UKnots, right.UKnots);
                var v = CommonBreaks(left.VKnots, right.VKnots);
                if ((long)(u.Length - 1) * (v.Length - 1) > MaximumExactGridCells)
                    continue;
                var equal = true;
                var collapsed = (byte)15;
                var edgeStarts = new ExactPole?[4];
                var bottom = new ExactBezierPatch?[u.Length - 1];
                var leftEdges = new ExactBezierPatch?[v.Length - 1];
                var seamU = true;
                var seamV = true;
                for (var i = 1; i < u.Length && equal; i++)
                for (var j = 1; j < v.Length; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (work++ >= BooleanSplineCoincidenceWork)
                        return null;
                    var a = left.Restrict(u[i - 1], u[i], v[j - 1], v[j], cancellationToken);
                    var b = right.Restrict(u[i - 1], u[i], v[j - 1], v[j], cancellationToken);
                    if (!SameBezierPatch(a, b, cancellationToken))
                    {
                        equal = false;
                        break;
                    }
                    if (j == 1)
                    {
                        ReadEdge(a, 0, fixedU: false, upper: false);
                        bottom[i - 1] = Boundary(a, fixedU: false, upper: false);
                    }
                    if (i == u.Length - 1)
                    {
                        ReadEdge(a, 1, fixedU: true, upper: true);
                        if (seamU)
                        {
                            // At a one-span axis, its first and last edge are in the same cell.
                            var opposite = leftEdges[j - 1] ?? Boundary(a, fixedU: true, upper: false);
                            if (work++ >= BooleanSplineCoincidenceWork)
                                return null;
                            seamU = SameBezierPatch(opposite, Boundary(a, fixedU: true, upper: true), cancellationToken);
                        }
                    }
                    if (j == v.Length - 1)
                    {
                        ReadEdge(a, 2, fixedU: false, upper: true);
                        if (seamV)
                        {
                            if (work++ >= BooleanSplineCoincidenceWork)
                                return null;
                            seamV = SameBezierPatch(bottom[i - 1]!, Boundary(a, fixedU: false, upper: true), cancellationToken);
                        }
                    }
                    if (i == 1)
                    {
                        ReadEdge(a, 3, fixedU: true, upper: false);
                        leftEdges[j - 1] = Boundary(a, fixedU: true, upper: false);
                    }
                }
                if (equal)
                    return new(map, collapsed, (byte)((seamU ? 10 : 0) | (seamV ? 5 : 0)));

                void ReadEdge(ExactBezierPatch patch, int edge, bool fixedU, bool upper)
                {
                    if ((collapsed & 1 << edge) == 0)
                        return;
                    var fixedIndex = upper ? fixedU ? patch.DegreeU : patch.DegreeV : 0;
                    var degree = fixedU ? patch.DegreeV : patch.DegreeU;
                    for (var k = 0; k <= degree; k++)
                    {
                        var pole = fixedU ? patch.At(fixedIndex, k) : patch.At(k, fixedIndex);
                        var start = edgeStarts[edge] ?? pole;
                        edgeStarts[edge] = start;
                        if (!start.HasSamePoint(pole))
                        {
                            collapsed &= (byte)(15 ^ (1 << edge));
                            return;
                        }
                    }
                }
            }
        }
        catch (ArithmeticException)
        {
            // An exceeded exact arithmetic bound leaves the pair to the general intersection search.
        }
        return null;

        static bool SupportsOriginal(PreparedSplineIntersectionPatch chart)
        {
            if (chart.HomogeneousSource is not { } source)
                return Math.Max(chart.SourceSurface.DegreeU, chart.SourceSurface.DegreeV) <= MaximumExactPatchDegree;
            if (Math.Max(source.DegreeU, source.DegreeV) > MaximumExactPatchDegree)
                return false;
            // Native exact coincidence requires positive weights on the untouched original net,
            // even when an intersection restriction has removed its signed weights.
            foreach (var pole in source.ControlPoints)
                if (!(pole.Weight > 0))
                    return false;
            return true;
        }

        static long CountPieces(PreparedSourceChart chart) =>
            (long)(CommonBreaks(chart.UKnots, []).Length - 1) * (CommonBreaks(chart.VKnots, []).Length - 1);

        static ExactBezierPatch Boundary(ExactBezierPatch patch, bool fixedU, bool upper)
        {
            var degree = fixedU ? patch.DegreeV : patch.DegreeU;
            var fixedIndex = upper ? fixedU ? patch.DegreeU : patch.DegreeV : 0;
            var poles = new ExactPole[degree + 1];
            for (var i = 0; i < poles.Length; i++)
                poles[i] = fixedU ? patch.At(fixedIndex, i) : patch.At(i, fixedIndex);
            return fixedU ? new(0, degree, poles) : new(degree, 0, poles);
        }
    }

    private sealed class PreparedSourceChart
    {
        private readonly PreparedSplineIntersectionPatch _patch;
        private readonly BooleanSplineAffineMap _map;
        private readonly int _sourceCountV;
        internal int DegreeU { get; }
        internal int DegreeV { get; }
        internal int CountU => UKnots.Length - DegreeU - 1;
        internal int CountV => VKnots.Length - DegreeV - 1;
        internal Exact[] UKnots { get; }
        internal Exact[] VKnots { get; }
        internal bool HasDenseKnots => (long)UKnots.Length + VKnots.Length > 256;

        internal PreparedSourceChart(PreparedSplineIntersectionPatch patch, BooleanSplineAffineMap map, CancellationToken token)
        {
            _patch = patch;
            _map = map;
            var degreeU = patch.HomogeneousSource?.DegreeU ?? patch.SourceSurface.DegreeU;
            var degreeV = patch.HomogeneousSource?.DegreeV ?? patch.SourceSurface.DegreeV;
            var ku = patch.HomogeneousSource is { } homogeneous ? homogeneous.KnotsU : patch.SourceSurface.KnotsU;
            var kv = patch.HomogeneousSource is { } h ? h.KnotsV : patch.SourceSurface.KnotsV;
            _sourceCountV = kv.Length - degreeV - 1;
            var domain = patch.Surface.ActiveSurfaceBounds;
            DegreeU = map.Swap ? degreeV : degreeU;
            DegreeV = map.Swap ? degreeU : degreeV;
            UKnots = Normalize(map.Swap ? kv : ku, map.Swap ? domain.V : domain.U, map.ReverseU, token);
            VKnots = Normalize(map.Swap ? ku : kv, map.Swap ? domain.U : domain.V, map.ReverseV, token);
        }

        private static Exact[] Normalize(ReadOnlySpan<double> knots, ParameterInterval domain, bool reverse, CancellationToken token)
        {
            var minimum = Exact.FromDouble(domain.Min);
            var width = Exact.FromDouble(domain.Max) - minimum;
            var result = new Exact[knots.Length];
            for (var i = 0; i < result.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var value = (Exact.FromDouble(knots[reverse ? knots.Length - 1 - i : i]) - minimum) / width;
                result[i] = reverse ? Exact.One - value : value;
            }
            return result;
        }

        // The four probes of bspline_coincide.rs::fp_map_has_point_mismatch still work
        // past the 256-knot raw witness limit. Use the original homogeneous blossom so
        // even a probe at a continuous knot compares exact points on the applied domain.
        // A mismatch rules out this whole chart map only. Equal probes prove nothing.
        internal bool HasPointMismatch(PreparedSourceChart other, CancellationToken token)
        {
            ReadOnlySpan<(double U, double V)> probes = [(.5, .5), (.25, .75), (.75, .25), (.375, .125)];
            try
            {
                foreach (var (u, v) in probes)
                {
                    token.ThrowIfCancellationRequested();
                    var x = Exact.FromDouble(u);
                    var y = Exact.FromDouble(v);
                    if (!ReadPoint(x, y, token).HasSamePoint(other.ReadPoint(x, y, token)))
                        return true;
                }
            }
            catch (ArithmeticException)
            {
                // A bounded probe may run out of bits even when the knot cells are representable.
            }
            return false;
        }

        private ExactPole ReadPoint(Exact u, Exact v, CancellationToken token)
        {
            var i = ExactSplineChart.FindSpan(UKnots, DegreeU, CountU, u);
            var j = ExactSplineChart.FindSpan(VKnots, DegreeV, CountV, v);
            var rows = new ExactPole[DegreeU + 1];
            var line = new ExactPole[DegreeV + 1];
            var work = new ExactPole[line.Length];
            for (var k = 0; k < rows.Length; k++)
            {
                token.ThrowIfCancellationRequested();
                for (var l = 0; l < line.Length; l++)
                    line[l] = ReadPole(i - DegreeU + k, j - DegreeV + l);
                rows[k] = ExactSplineChart.Blossom(line, work, VKnots, j, v, v, DegreeV);
            }
            return ExactSplineChart.Blossom(rows, new ExactPole[rows.Length], UKnots, i, u, u, DegreeU);
        }

        internal ExactBezierPatch Restrict(Exact u0, Exact u1, Exact v0, Exact v1, CancellationToken token)
        {
            var i = ExactSplineChart.FindSpan(UKnots, DegreeU, CountU, u0);
            var j = ExactSplineChart.FindSpan(VKnots, DegreeV, CountV, v0);
            if (!(UKnots[i] <= u0 && u0 < u1 && u1 <= UKnots[i + 1] &&
                  VKnots[j] <= v0 && v0 < v1 && v1 <= VKnots[j + 1]))
                throw new ArithmeticException("The original source intersection cell crosses a knot span.");
            var nu = DegreeU + 1;
            var nv = DegreeV + 1;
            var intermediate = new ExactPole[nu * nv];
            var result = new ExactPole[intermediate.Length];
            var lineV = new ExactPole[nv];
            var workV = new ExactPole[nv];
            for (var k = 0; k < nu; k++)
            {
                token.ThrowIfCancellationRequested();
                for (var l = 0; l < nv; l++)
                    lineV[l] = ReadPole(i - DegreeU + k, j - DegreeV + l);
                for (var l = 0; l < nv; l++)
                    intermediate[k * nv + l] = ExactSplineChart.Blossom(lineV, workV, VKnots, j, v0, v1, l);
            }
            var lineU = new ExactPole[nu];
            var workU = new ExactPole[nu];
            for (var l = 0; l < nv; l++)
            {
                token.ThrowIfCancellationRequested();
                for (var k = 0; k < nu; k++)
                    lineU[k] = intermediate[k * nv + l];
                for (var k = 0; k < nu; k++)
                    result[k * nv + l] = ExactSplineChart.Blossom(lineU, workU, UKnots, i, u0, u1, k);
            }
            return new(DegreeU, DegreeV, result);
        }

        private ExactPole ReadPole(int i, int j)
        {
            if (_map.ReverseU)
                i = CountU - 1 - i;
            if (_map.ReverseV)
                j = CountV - 1 - j;
            var index = _map.Swap ? j * _sourceCountV + i : i * _sourceCountV + j;
            if (_patch.HomogeneousSource is { } homogeneous)
            {
                var h = homogeneous.ControlPoints[index];
                return new(Exact.FromDouble(h.Numerator.X), Exact.FromDouble(h.Numerator.Y), Exact.FromDouble(h.Numerator.Z),
                    Exact.FromDouble(h.Weight));
            }
            var source = _patch.SourceSurface;
            var p = source.ControlPoints[index];
            var weight = source.Weights.IsEmpty ? Exact.One : Exact.FromDouble(source.Weights[index]);
            return new(Exact.FromDouble(p.X) * weight, Exact.FromDouble(p.Y) * weight, Exact.FromDouble(p.Z) * weight, weight);
        }
    }

    private static bool RequiresOriginalCoincidenceSource(PreparedSplineIntersectionPatch patch) =>
        patch.HomogeneousSource is not null || !ReferenceEquals(patch.Surface, patch.SourceSurface);

    private static bool HasProjectedCoincidence(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        CancellationToken cancellationToken) =>
        (RequiresOriginalCoincidenceSource(first) || RequiresOriginalCoincidenceSource(second)) &&
        (HaveIdenticalSplineCharts(first.Surface, second.Surface) ||
         CertifyBooleanCommonGrid(first.Surface, second.Surface, cancellationToken).Map.HasValue);

    private static bool TryTracePreparedExactCoincidence(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        PreparedExactCoincidence proof, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SplineTraceIntersection? intersection)
    {
        intersection = null;
        var domain = first.Surface.ActiveSurfaceBounds;
        Point2d[] corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        var pieces = new List<FittedSplineIntersectionTrace>(4);
        for (var i = 0; i < corners.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (((proof.CollapsedEdges | proof.CancelledSeamEdges) & (1 << i)) != 0)
                continue;
            var from = corners[i];
            var to = corners[(i + 1) % corners.Length];
            var curve = i % 2 == 0 ? first.Surface.CreateIsoCurveAtV(from.Y) : first.Surface.CreateIsoCurveAtU(from.X);
            if (!curve.IsClamped)
                curve = curve.Extract(new(curve.DomainStart, curve.DomainEnd));
            if (i >= 2)
                curve = curve.Reverse();
            var parametersA = Line(from, to, curve);
            var parametersB = Line(MapCorner(from), MapCorner(to), curve);
            var worst = 0d;
            var knots = curve.Knots;
            for (var k = 1; k < knots.Length; k++)
            {
                if (knots[k] == knots[k - 1])
                    continue;
                for (var j = 0; j <= 4; j++)
                {
                    var t = double.Lerp(knots[k - 1], knots[k], j / 4d);
                    var p = curve.Evaluate(t);
                    var a = parametersA.Evaluate(t);
                    var b = parametersB.Evaluate(t);
                    worst = Math.Max(worst, p.OffsetFrom(first.EvaluateIntersectionSource(domain.Clamp(new(a.X, a.Y)))).Length);
                    worst = Math.Max(worst, p.OffsetFrom(second.EvaluateIntersectionSource(second.Surface.ActiveSurfaceBounds.Clamp(
                        new(b.X, b.Y)))).Length);
                    if (!(worst <= tolerance))
                        return false;
                }
            }
            pieces.Add(new(curve, parametersA, parametersB, true, worst) { IsCoincidentBoundary = true });
        }
        if (pieces.Count == 0)
            return false;
        intersection = new(pieces.ToArray(), [], []);
        return true;

        Point2d MapCorner(Point2d uv)
        {
            // The only mapped values are source rectangle corners. Select the exact
            // target endpoint after reversal and axis exchange, with no normalized rounding.
            var map = proof.Map;
            var upperU = (uv.X == domain.Max.X) != map.ReverseU;
            var upperV = (uv.Y == domain.Max.Y) != map.ReverseV;
            var target = second.Surface.ActiveSurfaceBounds;
            return new((map.Swap ? upperV : upperU) ? target.Max.X : target.Min.X,
                (map.Swap ? upperU : upperV) ? target.Max.Y : target.Min.Y);
        }

        static BSplineCurve Line(Point2d start, Point2d end, BSplineCurve curve)
        {
            // Each UV coordinate is affine in the spatial knot clock. Its polynomial
            // coefficients are the values at the Greville sites even on a rational edge.
            var controls = new Point3d[curve.ControlPoints.Length];
            var length = curve.DomainEnd - curve.DomainStart;
            for (var i = 0; i < controls.Length; i++)
            {
                var t = curve.GetGrevilleAbscissa(i);
                var fraction = double.IsFinite(length)
                    ? (t - curve.DomainStart) / length
                    : (.5 * t - .5 * curve.DomainStart) / (.5 * curve.DomainEnd - .5 * curve.DomainStart);
                controls[i] = new(double.Lerp(start.X, end.X, fraction), double.Lerp(start.Y, end.Y, fraction), 0);
            }
            return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots);
        }
    }
}
