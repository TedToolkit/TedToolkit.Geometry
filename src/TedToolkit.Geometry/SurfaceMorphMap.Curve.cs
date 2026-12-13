// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts refit_curve and certify_curve_fit in SolidCore's deform/brep.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    /// <summary>Refits the image of a bounded spatial spline under this morph.</summary>
    /// <param name="source">The polynomial or positive-weight rational source curve.</param>
    /// <param name="interval">A finite positive-length interval within the source knots.</param>
    /// <param name="tolerance">The finite positive model-space error limit.</param>
    /// <param name="curve">The refit on the original parameter interval on success.</param>
    /// <param name="deviationBound">The outward upper bound on the paired-parameter error on success.</param>
    /// <param name="cancellationToken">Cancels the interpolation and proof search between evaluations.</param>
    /// <returns>True when the image is certified across the whole interval within the fitting budget.</returns>
    /// <remarks>The proof uses the limits from within the requested interval at its endpoints. The source must
    /// be position-continuous in its interior, and the map must provide a position enclosure along the entire curve.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRefitCurve(BSplineCurve source, ParameterInterval interval, double tolerance,
        [NotNullWhen(true)] out BSplineCurve? curve, out double deviationBound, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length) && source.DomainStart <= interval.Min &&
            interval.Max <= source.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        curve = null;
        deviationBound = 0;

        var knots = source.Knots;
        for (var i = source.Degree + 1; i < source.ControlPoints.Length; i++)
        {
            if (interval.Min < knots[i] && knots[i] < interval.Max && knots[i - source.Degree] == knots[i])
                return false;
        }

        if (_options.Scale == 0 && source.DomainStart == interval.Min && source.DomainEnd == interval.Max)
        {
            curve = source;
            return true;
        }

        var graphFit = PrepareNormalGraphFit(source.ControlPoints, source.Weights);
        const int maximumSites = 65;
        Span<Point3d> samples = stackalloc Point3d[maximumSites];
        Span<double> stations = stackalloc double[maximumSites];
        for (var count = 9; count <= maximumSites; count = 2 * count - 1)
        {
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = interval.Evaluate(i / (count - 1d));
                var side = i == count - 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
                if ((i > 0 && !(t > stations[i - 1])) || !TryMapStation(t, side, out samples[i]))
                    return false;
                stations[i] = t;
            }

            BSplineCurve candidate;
            try
            {
                candidate = BSplineCurve.Interpolate(samples[..count], stations[..count]);
            }
            catch (ArithmeticException)
            {
                return false;
            }
            if (!TryCertifyCurveFit(source, candidate, stations[..count], tolerance, graphFit, cancellationToken, out var proof))
                continue;
            curve = candidate;
            deviationBound = proof;
            return true;
        }
        return false;

        bool TryMapStation(double parameter, SplineKnotSide side, out Point3d point) =>
            TryMapPoint(source.Evaluate(parameter, side), out point) ||
            graphFit is not null && SurfaceCertification.TryReadGapCurveJet(source, parameter, 0, side, out var jet) &&
            TryReadGraphFitStation(graphFit, jet.Position, out point);
    }

    private bool TryCertifyCurveFit(BSplineCurve source, BSplineCurve candidate, ReadOnlySpan<double> stations,
        double tolerance, NormalGraph.Fit? graphFit, CancellationToken cancellationToken, out double deviationBound)
    {
        const int spanLimit = 4096;
        const int depthLimit = 10;
        deviationBound = 0;
        var stack = new Stack<(Interval Span, int Depth)>(stations.Length);
        for (var i = 1; i < stations.Length; i++)
            stack.Push((new(stations[i - 1], stations[i]), 0));
        var visited = 0;
        while (stack.TryPop(out var cell))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++visited > spanLimit)
                return false;
            var span = cell.Span;
            var midpoint = span.Low + (span.High - span.Low) / 2;
            if (TryBoundFitError(source, candidate, span, midpoint, graphFit, out var bound, out var sampleGap))
            {
                if (sampleGap > tolerance)
                    return false;
                if (bound <= tolerance)
                {
                    deviationBound = Math.Max(deviationBound, bound);
                    continue;
                }
            }
            if (cell.Depth == depthLimit || !(span.Low < midpoint && midpoint < span.High))
                return false;
            stack.Push((new(span.Low, midpoint), cell.Depth + 1));
            stack.Push((new(midpoint, span.High), cell.Depth + 1));
        }
        return true;
    }

    private bool TryBoundFitError(BSplineCurve source, BSplineCurve candidate, Interval span, double midpoint,
        NormalGraph.Fit? graphFit, out double bound, out double sampleGap)
    {
        bound = double.PositiveInfinity;
        sampleGap = 0;
        if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(source, midpoint, 0, out var sourceMiddle) ||
            !SurfaceCertification.TryReadGapCurveJetAcrossSpans(candidate, midpoint, 0, out var candidateMiddle) ||
            !TryEncloseFitCenter(sourceMiddle.Position, graphFit, out var mappedMiddle))
            return false;

        var centered = candidateMiddle.Position - mappedMiddle;
        sampleGap = centered.ScaledLength().Low;
        if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(source, span, 1, out var sourceJet) ||
            !SurfaceCertification.TryReadGapCurveJetAcrossSpans(candidate, span, 1, out var candidateJet))
            return false;

        var enclosures = EncloseFitCell(sourceJet.Position, graphFit);
        if (enclosures.Jacobian is { } jacobian)
        {
            var mappedDerivative = ApplyJacobian(jacobian, sourceJet.First);
            bound = (centered + (candidateJet.First - mappedDerivative) * (span - midpoint)).ScaledLength().High;
        }
        if (enclosures.Position is { } mappedBounds)
            bound = Math.Min(bound, (candidateJet.Position - mappedBounds).ScaledLength().High);
        return double.IsFinite(bound);
    }
}
