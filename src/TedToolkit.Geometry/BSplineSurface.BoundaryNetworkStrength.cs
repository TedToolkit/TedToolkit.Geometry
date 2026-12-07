// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the endpoint speed factors and independent placement shifts in solidcore/src/nurbs/network.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static BSplineCurve PlaceBoundaryCurveWithSpeed(BSplineCurve source, double[] witnessed, double[] sites,
        ReadOnlySpan<Point3d> targets, double startStrength, double endStrength, ref double movement, CancellationToken cancellationToken)
    {
        var pieces = new List<BSplineJoinSegment>();
        var unshifted = new List<BSplineCurve>();
        for (var i = 1; i < sites.Length; i++)
        {
            var original = new ParameterInterval(witnessed[i - 1], witnessed[i]);
            var common = new ParameterInterval(sites[i - 1], sites[i]);
            var start = i == 1 ? startStrength : 1;
            var end = i == sites.Length - 1 ? endStrength : 1;
            var warp = CreateBoundarySpeedWarp(start, end, singleInterval: sites.Length == 2);
            var startShift = targets[i - 1].OffsetFrom(source.Evaluate(original.Min, SplineKnotSide.Right));
            var endShift = targets[i].OffsetFrom(source.Evaluate(original.Max, SplineKnotSide.Left));
            var spans = source.GetBezierSpans(original);
            var previous = 0d;
            for (var j = 0; j < spans.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var span = spans[j];
                var stop = j + 1 == spans.Length ? 1 : ReadBoundaryWarpParameter(warp, ReadBoundaryFraction(original, span.DomainEnd));
                var lowerSite = common.Evaluate(previous);
                var upperSite = common.Evaluate(stop);
                if (!(upperSite > lowerSite))
                    throw new ArithmeticException("A speed-adjusted boundary span cannot be separated in double precision.");
                var mapped = new ParameterInterval(lowerSite, upperSite);
                var adjusted = warp is null ? span.Reparameterize(mapped) : ComposeBoundarySpeedSpan(span, original, warp, previous, stop, mapped);
                unshifted.Add(adjusted);
                var controls = new Point3d[adjusted.ControlPoints.Length];
                for (var k = 0; k < controls.Length; k++)
                {
                    var fraction = ReadBoundaryFraction(common, adjusted.GetGrevilleAbscissa(k));
                    var shift = startShift.Scale(1 - fraction).Add(endShift.Scale(fraction));
                    controls[k] = adjusted.ControlPoints[k].Along(shift, 1);
                }
                if (j == 0)
                    controls[0] = targets[i - 1];
                if (j + 1 == spans.Length)
                    controls[^1] = targets[i];
                pieces.Add(new(BSplineCurve.FromControlNet(adjusted.Degree, controls, adjusted.Knots)));
                previous = stop;
            }
        }
        var joined = BSplineCurve.Join(CollectionsMarshal.AsSpan(pieces)) ??
            throw new ArithmeticException("The speed-adjusted boundary curve could not be joined.");
        foreach (var sourceSpan in unshifted)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var result = joined.Extract(new(sourceSpan.DomainStart, sourceSpan.DomainEnd));
            movement = Math.Max(movement, sourceSpan.GetCertifiedDeviationBound(result));
        }
        return joined;
    }

    private static BSplineCurve? CreateBoundarySpeedWarp(double start, double end, bool singleInterval)
    {
        if (start == 1 && end == 1)
            return null;
        // With one bracket the end speeds are cubic Hermite data. A quartic at either end of a
        // longer curve keeps the identity map's first and second derivatives at the inner station.
        Point3d[] controls = singleInterval ? [default, new(start / 3, 0, 0), new(1 - end / 3, 0, 0), new(1, 0, 0)] :
            [default, new(start / 4, 0, 0), new(.5, 0, 0), new(1 - end / 4, 0, 0), new(1, 0, 0)];
        return BSplineCurve.FromControlNet(controls.Length - 1, controls, BernsteinPolynomial.UnitKnots(controls.Length));
    }

    private static double ReadBoundaryWarpParameter(BSplineCurve? warp, double value)
    {
        if (warp is null)
            return value;
        var lower = 0d;
        var upper = 1d;
        for (var i = 0; i < 64; i++)
        {
            var middle = lower + (upper - lower) * .5;
            if (warp.Evaluate(middle).X < value)
                lower = middle;
            else
                upper = middle;
        }
        return lower + (upper - lower) * .5;
    }

    private static BSplineCurve ComposeBoundarySpeedSpan(BSplineCurve span, ParameterInterval original, BSplineCurve warp,
        double start, double end, ParameterInterval common)
    {
        var degree = span.Degree * warp.Degree;
        if (degree > 17)
            throw new NotSupportedException("The transverse speed map exceeds the supported polynomial certificate degree.");
        var warpSpan = warp.Extract(new(start, end));
        var lower = ReadBoundaryFraction(original, span.DomainStart);
        var upper = ReadBoundaryFraction(original, span.DomainEnd);
        var interval = new ParameterInterval(lower, upper);
        Span<RoundedInterval> parameter = stackalloc RoundedInterval[warp.Degree + 1];
        Span<RoundedInterval> complement = stackalloc RoundedInterval[parameter.Length];
        parameter[0] = 0;
        parameter[^1] = 1;
        complement[0] = 1;
        complement[^1] = 0;
        for (var i = 1; i < parameter.Length - 1; i++)
        {
            parameter[i] = ReadBoundaryFraction(interval, warpSpan.ControlPoints[i].X);
            complement[i] = 1 - parameter[i];
        }
        var basis = RoundedBernstein.ComposeBasis(parameter, complement, span.Degree);
        var controls = new Point3d[degree + 1];
        var origin = controls[0] = span.ControlPoints[0];
        controls[^1] = span.ControlPoints[^1];
        for (var i = 1; i < degree; i++)
        {
            var sum = default(Vector3d);
            for (var j = 1; j <= span.Degree; j++)
            {
                var coefficient = basis[j][i];
                sum = sum.Add(span.ControlPoints[j].OffsetFrom(origin).Scale(double.Lerp(coefficient.Low, coefficient.High, .5)));
            }
            controls[i] = origin.Along(sum, 1);
        }
        return BSplineCurve.FromControlNet(degree, controls, BernsteinPolynomial.UnitKnots(controls.Length)).Reparameterize(common);
    }

    private static double ReadBoundaryFraction(ParameterInterval interval, double value) => (value - interval.Min) / interval.Length;
}
