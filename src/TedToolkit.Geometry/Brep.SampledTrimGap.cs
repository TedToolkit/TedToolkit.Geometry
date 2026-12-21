// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p3.rs::sampled_trim_gap and trim_seen_past.

namespace TedToolkit.Geometry;

/// <summary>Distances measured at samples of a UV trim's image and its spatial edge.</summary>
/// <param name="Along">The largest distance from a trim sample to the nearest edge points reached by local Newton steps.</param>
/// <param name="Endpoints">The largest distance between corresponding endpoints at equal parameters.</param>
/// <param name="SampleCount">The number of distinct parameters used in the along-edge scan, excluding the additional endpoint checks.</param>
public readonly record struct BrepSampledTrimGap(double Along, double Endpoints, int SampleCount)
{
    /// <summary>Gets the largest observed distance. The result is a sample measurement, without a bound between the sites.</summary>
    public double Maximum => Math.Max(Along, Endpoints);
}

public sealed partial class Brep
{
    private const int TrimGapEvenPieces = 32;
    private const int TrimGapSpanPieces = 4;
    private const int TrimGapMaximumSamples = 4096;
    private const int TrimGapNewtonSteps = 6;

    /// <summary>Samples the gap from a UV trim's image on its original face support to its spatial edge.</summary>
    /// <param name="edgeUse">The edge occurrence in the original face loop order.</param>
    /// <param name="gap">The observed distances on success, or the default value if they cannot be measured.</param>
    /// <param name="cancellationToken">Cancels the scan between sampling sites.</param>
    /// <returns>True when all sample evaluations succeed.</returns>
    /// <remarks>The scan covers 32 equal pieces of the original edge interval and, when the sample budget permits,
    /// four equal pieces of each knot span of the trim and spatial spline. The trim's intrinsic parameter interval
    /// must contain the edge interval. Up to six clamped Newton iterations find nearby spatial edge points;
    /// corresponding endpoints are checked separately. The result describes the sampled sites.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or occurrence index is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySampleEdgeTrimGap(BrepEdgeUseReference edgeUse, out BrepSampledTrimGap gap,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = RequireFaceForQuery(edgeUse.Face);
        if ((uint)edgeUse.LoopIndex >= face.Loops.Length)
            throw new ArgumentOutOfRangeException(nameof(edgeUse));
        var loop = GetLoop(face.Loops[edgeUse.LoopIndex]);
        if ((uint)edgeUse.TrimIndex >= loop.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(edgeUse));
        var trim = loop.GetTrim(edgeUse.TrimIndex);
        gap = default;
        return trim.Edge is { } edge && TrySampleTrimGap(face, GetEdge(edge), trim.ParameterCurve, out gap, cancellationToken);
    }

    internal static bool TrySampleTrimGap(BrepFace face, BrepEdge edge, ICurve3d? trim, out BrepSampledTrimGap gap,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        gap = default;
        var interval = edge.Interval;
        if (trim is null || edge.Curve is null || !(interval.Length >= 0 && double.IsFinite(interval.Length)) ||
            !(trim.DomainStart <= interval.Min && interval.Max <= trim.DomainEnd))
            return false;

        var parameters = ReadTrimGapParameters(edge, trim);
        var along = 0d;
        foreach (var t in parameters)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadTrimGapSample(face, edge, trim, t, nearest: true, out var distance))
                return false;
            along = Math.Max(along, distance);
        }
        var endpoints = 0d;
        foreach (var t in new[] { interval.Min, interval.Max })
        {
            if (!TryReadTrimGapSample(face, edge, trim, t, nearest: false, out var distance))
                return false;
            endpoints = Math.Max(endpoints, distance);
        }
        gap = new(along, endpoints, parameters.Length);
        return true;
    }

    // A quick observation used to order the before/after coverage proofs. An evaluation
    // that cannot be made is not evidence of a gap exceeding the tolerance.
    internal static bool TrimGapSeenPast(BrepFace face, BrepEdge edge, ICurve3d? trim, double tolerance,
        out int inspected, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        inspected = 0;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var interval = edge.Interval;
        if (trim is null || edge.Curve is null || !(interval.Length >= 0 && double.IsFinite(interval.Length)))
            return false;
        foreach (var at in new[] { interval.Min, interval.Max })
            if (TryReadTrimGapSample(face, edge, trim, at, nearest: false, out var distance) && distance > tolerance)
                return true;

        for (var i = 0; i <= TrimGapEvenPieces; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = interval.Evaluate(i / (double)TrimGapEvenPieces);
            inspected++;
            if (TryReadTrimGapSample(face, edge, trim, t, nearest: true, out var distance) && distance > tolerance)
                return true;
        }
        return false;
    }

    private static double[] ReadTrimGapParameters(BrepEdge edge, ICurve3d trim)
    {
        var interval = edge.Interval;
        var parameters = new List<double>(TrimGapEvenPieces + 1);
        for (var i = 0; i <= TrimGapEvenPieces; i++)
            parameters.Add(interval.Evaluate(i / (double)TrimGapEvenPieces));
        AddKnotSamples(trim);
        AddKnotSamples(edge.Curve);
        return parameters.Where(double.IsFinite).Distinct().Order().ToArray();

        void AddKnotSamples(ICurve3d curve)
        {
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            ReadOnlySpan<double> knots = curve switch
            {
                BSplineCurve spline => spline.Knots,
                BSplineCurve2d spline => spline.Knots,
                HomogeneousBSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve2d spline => spline.Knots,
                _ => [],
            };
            if (knots.IsEmpty)
                return;

            var breaks = new List<double> { interval.Min };
            foreach (var knot in knots)
            {
                if (!(interval.Min < knot && knot < interval.Max) || knot == breaks[^1])
                    continue;
                breaks.Add(knot);
                if (parameters.Count + (long)(breaks.Count + 1) * TrimGapSpanPieces > TrimGapMaximumSamples)
                    return;
            }
            breaks.Add(interval.Max);
            if (parameters.Count + (long)breaks.Count * TrimGapSpanPieces > TrimGapMaximumSamples)
                return;
            for (var i = 1; i < breaks.Count; i++)
            {
                var a = breaks[i - 1];
                var b = breaks[i];
                for (var j = 1; j < TrimGapSpanPieces; j++)
                    parameters.Add(a + (b - a) * j / TrimGapSpanPieces);
                parameters.Add(b);
            }
        }
    }

    private static bool TryReadTrimGapSample(BrepFace face, BrepEdge edge, ICurve3d trim, double parameter,
        bool nearest, out double distance)
    {
        distance = double.PositiveInfinity;
        try
        {
            var t = nearest ? Math.Clamp(parameter, trim.DomainStart, trim.DomainEnd) : parameter;
            var uv = trim.Evaluate(t);
            if (!uv.IsFinite)
                return false;
            // Evaluate the original support outside its modeled face trim, as the native
            // sampling does with the surface owner detached.
            var point = face.ProceduralBlend?.Evaluate(uv.X, uv.Y) ?? face.ProceduralSweep?.Evaluate(uv.X, uv.Y) ??
                face.OffsetDefinition?.Evaluate(uv.X, uv.Y) ?? face.Plane?.Evaluate(uv.X, uv.Y) ??
                face.NurbsForm.EvaluateContinuedEndSpans(uv.X, uv.Y, 0,
                    Span<Vector3d>.Empty, SplineKnotSide.Right, SplineKnotSide.Right);
            if (!point.IsFinite)
                return false;
            if (!nearest)
            {
                distance = edge.Curve.Evaluate(parameter).OffsetFrom(point).Length;
                return double.IsFinite(distance);
            }

            var at = parameter;
            for (var i = 0; i < TrimGapNewtonSteps; i++)
            {
                var jet = edge.Curve.EvaluateJet(at, SplineKnotSide.Right);
                var residual = jet.Position.OffsetFrom(point);
                var length = residual.Length;
                if (!double.IsNaN(length))
                    distance = Math.Min(distance, length);
                var slope = jet.FirstDerivative.Dot(jet.FirstDerivative) + residual.Dot(jet.SecondDerivative);
                if (!(slope > 0 && double.IsFinite(slope)))
                    break;
                var next = edge.Interval.Clamp(at - residual.Dot(jet.FirstDerivative) / slope);
                if (!double.IsFinite(next) || next == at)
                    break;
                at = next;
            }
            return double.IsFinite(distance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
