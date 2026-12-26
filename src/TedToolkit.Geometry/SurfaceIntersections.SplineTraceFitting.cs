// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the chord-length Hermite fitting and refinement in solidcore-ssi/src/curves.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A spatial intersection and its two fitted UV splines on a shared parameter.</summary>
/// <param name="Curve">The spatial spline.</param>
/// <param name="FirstParameters">The UV spline on the first chart.</param>
/// <param name="SecondParameters">The UV spline on the second chart.</param>
/// <param name="IsTangent">Whether the fitted nodes have parallel or singular surface normals.</param>
/// <param name="MaximumSampledDeviation">The greatest observed gap between the spatial spline and either UV lift.</param>
public sealed record FittedSplineIntersectionTrace(BSplineCurve Curve, BSplineCurve FirstParameters,
    BSplineCurve SecondParameters, bool IsTangent, double MaximumSampledDeviation)
{
    /// <summary>Whether this piece bounds the overlap of chart rectangles on the same analytic support.</summary>
    public bool IsCoincidentBoundary { get; init; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Fits a smooth run of intersection witnesses on two spline charts.</summary>
    /// <param name="first">The first spline chart.</param>
    /// <param name="second">The second spline chart.</param>
    /// <param name="samples">Ordered witnesses within both charts. Use <see cref="TryFitSplineTracePieces"/> to split at seams, poles, or corners.</param>
    /// <param name="tolerance">The positive finite sampled distance allowed between the three curves.</param>
    /// <param name="fit">The fitted spatial curve and both parameter curves on success.</param>
    /// <param name="isClosed">Whether to connect the endpoints with periodic tangent estimates. Supply a seam witness once.</param>
    /// <param name="cancellationToken">Cancels the fit and midpoint refinement.</param>
    /// <returns>True when the fit meets the tolerance at its nodes and three interior samples per span.</returns>
    /// <exception cref="ArgumentNullException">A spline is null.</exception>
    /// <exception cref="ArgumentException">An input witness has nonfinite coordinates or lies outside its chart.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryFitSplineTrace(BSplineSurface first, BSplineSurface second, ReadOnlySpan<SurfaceIntersectionSample> samples,
        double tolerance, [NotNullWhen(true)] out FittedSplineIntersectionTrace? fit, bool isClosed = false,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        fit = null;
        var nodes = new List<SurfaceIntersectionSample>(samples.Length);
        foreach (var sample in samples)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ValidateSplineTraceSample(first, second, sample);
            if (nodes.Count == 0 || sample.Point.OffsetFrom(nodes[^1].Point).Length > tolerance * 1e-6)
                nodes.Add(sample);
        }
        if (nodes.Count < 2)
            return false;
        if (isClosed)
        {
            if (nodes[^1].Point.OffsetFrom(nodes[0].Point).Length <= tolerance * 1e-6)
                nodes.RemoveAt(nodes.Count - 1);
            if (nodes.Count < 3)
                return false;
            nodes.Add(nodes[0]);
        }

        return new SplineTraceFitter(first, second, tolerance, isClosed, cancellationToken).TryFit(nodes, out fit);
    }

    private static void ValidateSplineTraceSample(BSplineSurface first, BSplineSurface second, SurfaceIntersectionSample sample)
    {
        if (!sample.Point.IsFinite || !sample.FirstParameters.IsFinite || !sample.SecondParameters.IsFinite ||
            !first.ActiveSurfaceBounds.Contains(sample.FirstParameters) ||
            !second.ActiveSurfaceBounds.Contains(sample.SecondParameters))
            throw new ArgumentException("A witness lies outside its spline chart or has nonfinite coordinates.", "samples");
    }

    private sealed class SplineTraceFitter(BSplineSurface first, BSplineSurface second, double tolerance, bool periodic,
        CancellationToken cancellationToken, SplineTraceRuns? charts = null)
    {
        private readonly BSplineSurface[] _first = [first];
        private readonly BSplineSurface[] _second = [second];

        internal bool TryFit(List<SurfaceIntersectionSample> nodes, [NotNullWhen(true)] out FittedSplineIntersectionTrace? fit)
        {
            fit = null;
            for (var round = 0; round <= 6; round++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (round > 0)
                    charts?.PlacePoleEnds(nodes);
                if (!Build(nodes, out var candidate, out var parameters))
                    return false;
                var gap = 0d;
                var insertions = new List<(int Index, SurfaceIntersectionSample Sample)>();
                for (var i = 0; i < nodes.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var node = nodes[i];
                    var nodeError = Gap(node.Point, node.FirstParameters, node.SecondParameters);
                    if (!(nodeError <= tolerance))
                        return false;
                    gap = Math.Max(gap, nodeError);
                    if (i == 0)
                        continue;
                    var range = new ParameterInterval(parameters[i - 1], parameters[i]);
                    var spanGap = Math.Max(Measure(range.Evaluate(.25)), Math.Max(Measure(range.Midpoint), Measure(range.Evaluate(.75))));
                    gap = Math.Max(gap, spanGap);
                    if (spanGap <= tolerance || round == 6)
                        continue;
                    var mid = Read(range.Midpoint);
                    var chord = node.Point.OffsetFrom(nodes[i - 1].Point);
                    if (!chord.TryGetLengthAndDirection(out var length, out var direction) ||
                        !TrySettleTracePoint(_first, _second, new(mid, 0, 0), mid.Point, direction,
                            Math.Min(tolerance / 16, 1e-9 * length), out var settled))
                        continue;
                    var inserted = settled.Sample;
                    var fraction = inserted.Point.OffsetFrom(nodes[i - 1].Point).Dot(direction) / length;
                    if (fraction is > 0 and < 1 && first.ActiveSurfaceBounds.Contains(inserted.FirstParameters) &&
                        second.ActiveSurfaceBounds.Contains(inserted.SecondParameters))
                        insertions.Add((i, inserted));
                }
                if (gap <= tolerance)
                {
                    fit = candidate with { MaximumSampledDeviation = gap };
                    return true;
                }
                if (insertions.Count == 0)
                    return false;
                for (var i = insertions.Count - 1; i >= 0; i--)
                    nodes.Insert(insertions[i].Index, insertions[i].Sample);

                double Measure(double t)
                {
                    var sample = Read(t);
                    return Gap(sample.Point, sample.FirstParameters, sample.SecondParameters);
                }

                SurfaceIntersectionSample Read(double t)
                {
                    var a = candidate.FirstParameters.Evaluate(t);
                    var b = candidate.SecondParameters.Evaluate(t);
                    return new(candidate.Curve.Evaluate(t), new(a.X, a.Y), new(b.X, b.Y));
                }
            }
            return false;
        }

        private bool Build(List<SurfaceIntersectionSample> nodes, [NotNullWhen(true)] out FittedSplineIntersectionTrace? fit,
            out double[] stations)
        {
            fit = null;
            stations = new double[nodes.Count];
            var xyz = new Point3d[nodes.Count];
            var uv = new Point3d[nodes.Count];
            var st = new Point3d[nodes.Count];
            for (var i = 0; i < nodes.Count; i++)
            {
                var sample = nodes[i];
                xyz[i] = sample.Point;
                uv[i] = new(sample.FirstParameters.X, sample.FirstParameters.Y, 0);
                st[i] = new(sample.SecondParameters.X, sample.SecondParameters.Y, 0);
                if (i == 0)
                    continue;
                var t = stations[i - 1] + xyz[i].OffsetFrom(xyz[i - 1]).Length;
                if (!(t > stations[i - 1] && double.IsFinite(t)))
                    return false;
                stations[i] = t;
            }
            var spatial = BesselDerivatives(xyz, stations, periodic);
            var firstUv = BesselDerivatives(uv, stations, periodic);
            var secondUv = BesselDerivatives(st, stations, periodic);
            var tangent = true;
            for (var i = 0; i < nodes.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var node = nodes[i];
                var nearby = nodes[i == 0 ? 1 : i - 1];
                var haveFirst = ReadJet(first, 0, node.FirstParameters, nearby.FirstParameters, out var a);
                var haveSecond = ReadJet(second, 1, node.SecondParameters, nearby.SecondParameters, out var b);
                if (haveFirst && haveSecond)
                {
                    var cross = a.Normal.Cross(b.Normal);
                    if (cross.Length > 1e-3 && cross.TryNormalizeDirection(out var dir))
                    {
                        tangent = false;
                        var speed = spatial[i].Length;
                        var dot = dir.Dot(spatial[i]);
                        if (speed > 0 && Math.Abs(dot) >= .866 * speed)
                            spatial[i] = dir.Scale(Math.CopySign(speed, dot));
                    }
                }
                if (haveFirst && PullBack(a, spatial[i]) is { } aUv)
                    firstUv[i] = aUv;
                if (haveSecond && PullBack(b, spatial[i]) is { } bUv)
                    secondUv[i] = bUv;
                if (!spatial[i].IsFinite || !firstUv[i].IsFinite || !secondUv[i].IsFinite)
                    return false;
            }
            bool[] pinned = charts is null ? [] : nodes.Select(charts.IsPole).ToArray();
            LimitTraceAtEdges(first.ActiveSurfaceBounds, stations, uv, firstUv, periodic, pinned);
            LimitTraceAtEdges(second.ActiveSurfaceBounds, stations, st, secondUv, periodic, pinned);
            fit = new(BuildHermiteTrace(xyz, spatial, stations), BuildHermiteTrace(uv, firstUv, stations),
                BuildHermiteTrace(st, secondUv, stations), tangent, 0);
            return true;

            bool ReadJet(BSplineSurface surface, int side, Point2d at, Point2d toward, out TraceJet jet) =>
                charts is null ? TryReadTraceJet(surface, at, allowContinuation: false, out jet) :
                charts.TryReadFitJet(side, at, toward, out jet);
        }

        private double Gap(Point3d point, Point2d uv, Point2d st)
        {
            const double slack = 32 * 2.220446049250313e-16;
            var a = first.ActiveSurfaceBounds;
            var b = second.ActiveSurfaceBounds;
            if (!a.Contains(uv, slack * a.MaximumLength) || !b.Contains(st, slack * b.MaximumLength))
                return double.PositiveInfinity;
            uv = a.Clamp(uv);
            st = b.Clamp(st);
            if (charts is null)
                return Math.Max(point.OffsetFrom(first.Evaluate(uv.X, uv.Y)).Length,
                    point.OffsetFrom(second.Evaluate(st.X, st.Y)).Length);

            // The preparation net can have changed during homogeneous restriction and projection.
            // Measure the fit on the input surfaces, in the original parameter clocks.
            try
            {
                return Math.Max(point.OffsetFrom(charts.ReadFitPoint(0, uv)).Length,
                    point.OffsetFrom(charts.ReadFitPoint(1, st)).Length);
            }
            catch (ArithmeticException)
            {
                return double.PositiveInfinity;
            }
        }

        private static Vector3d? PullBack(TraceJet jet, Vector3d tangent)
        {
            var scale = Math.Max(jet.U.MaximumMagnitude, jet.V.MaximumMagnitude);
            var u = jet.U.Divide(scale);
            var v = jet.V.Divide(scale);
            var g00 = u.Dot(u);
            var g01 = u.Dot(v);
            var g11 = v.Dot(v);
            var det = u.Cross(v).LengthSquared;
            var half = .5 * (g00 + g11);
            var largest = half + Math.Sqrt(Math.Max(0, half * half - det));
            if (!(det > 1e-6 * largest * largest))
                return null;
            var rhs = tangent.Divide(scale);
            var q0 = u.Dot(rhs);
            var q1 = v.Dot(rhs);
            var result = new Vector3d((g11 * q0 - g01 * q1) / det, (g00 * q1 - g01 * q0) / det, 0);
            return result.IsFinite ? result : null;
        }
    }

    private static Vector3d[] BesselDerivatives(Point3d[] points, double[] t, bool periodic)
    {
        var rates = new Vector3d[t.Length - 1];
        var widths = new double[rates.Length];
        for (var i = 0; i < rates.Length; i++)
        {
            widths[i] = t[i + 1] - t[i];
            rates[i] = points[i + 1].OffsetFrom(points[i]).Divide(widths[i]);
        }
        var d = new Vector3d[t.Length];
        for (var i = 1; i + 1 < t.Length; i++)
            d[i] = Blend(i - 1, i);
        d[0] = periodic ? Blend(rates.Length - 1, 0) : End(0, 1);
        d[^1] = periodic ? d[0] : End(rates.Length - 1, rates.Length - 2);
        return d;

        Vector3d Blend(int a, int b)
        {
            var g = widths[a] / (widths[a] + widths[b]);
            return rates[a].Scale(1 - g).Add(rates[b].Scale(g));
        }

        Vector3d End(int a, int b)
        {
            if (rates.Length == 1)
                return rates[0];
            var g = widths[a] / (widths[a] + widths[b]);
            return rates[a].Add(rates[a].Subtract(rates[b]).Scale(g));
        }
    }

    private static void LimitTraceAtEdges(Bounds2d chart, double[] t, Point3d[] values, Vector3d[] derivatives,
        bool periodic, bool[] pinned)
    {
        Limit(chart.U, point => point.X, rate => rate.X, (rate, value) => new(value, rate.Y, 0));
        Limit(chart.V, point => point.Y, rate => rate.Y, (rate, value) => new(rate.X, value, 0));

        void Limit(ParameterInterval range, Func<Point3d, double> coordinate, Func<Vector3d, double> component,
            Func<Vector3d, double, Vector3d> withComponent)
        {
            for (var i = 1; i < values.Length; i++)
            {
                var a = coordinate(values[i - 1]);
                var b = coordinate(values[i]);
                if (!NearEdge(a) && !NearEdge(b) && (pinned.Length == 0 || !pinned[i - 1] && !pinned[i]))
                    continue;
                var slope = (b - a) / (t[i] - t[i - 1]);
                var p = slope == 0 ? 0 : Math.Max(0, component(derivatives[i - 1]) / slope);
                var q = slope == 0 ? 0 : Math.Max(0, component(derivatives[i]) / slope);
                var magnitude = double.Hypot(p, q);
                var factor = magnitude > 3 ? 3 / magnitude : 1;
                derivatives[i - 1] = withComponent(derivatives[i - 1], factor * p * slope);
                derivatives[i] = withComponent(derivatives[i], factor * q * slope);
            }
            if (periodic)
            {
                var a = component(derivatives[0]);
                var b = component(derivatives[^1]);
                var common = Math.Sign(a) == Math.Sign(b) ? Math.CopySign(Math.Min(Math.Abs(a), Math.Abs(b)), a) : 0;
                derivatives[0] = withComponent(derivatives[0], common);
                derivatives[^1] = withComponent(derivatives[^1], common);
            }

            bool NearEdge(double x) => Math.Min(x - range.Min, range.Max - x) <= .01 * range.Length;
        }
    }

    private static BSplineCurve BuildHermiteTrace(Point3d[] points, Vector3d[] derivatives, double[] stations)
    {
        var controls = new Point3d[checked(points.Length * 2)];
        var knots = new double[checked(controls.Length + 4)];
        controls[0] = points[0];
        controls[^1] = points[^1];
        for (var i = 1; i < points.Length; i++)
        {
            var step = (stations[i] - stations[i - 1]) / 3;
            controls[2 * i - 1] = points[i - 1].Along(derivatives[i - 1], step);
            controls[2 * i] = points[i].Along(derivatives[i], -step);
            if (i + 1 < points.Length)
                knots[2 * i + 2] = knots[2 * i + 3] = stations[i];
        }
        knots.AsSpan(controls.Length).Fill(stations[^1]);
        return new(3, controls, knots);
    }
}
