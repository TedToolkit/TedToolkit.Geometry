// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lift and radial offset enclosures in SolidCore's surface/procedural_sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class ScrewSweepSurface3d
{
    private bool TryBoundAngleChange(ReadOnlySpan<double> stations, ReadOnlySpan<double> halves, out double bound)
    {
        bound = 0;
        var angleChange = 0d;
        for (var i = 0; i < halves.Length; i++)
        {
            var half = halves[i];
            if (!(half / 2 > 0 && half <= Math.Tau / 16))
                return false;
            var width = (RoundedInterval)stations[i + 1] - stations[i];
            // With both tangents below one the difference of the two atan charts
            // is monotone in |s| on the span. Its extremum is at an endpoint.
            angleChange = Math.Max(angleChange, ((RoundedInterval)half - width / 2).Magnitude);
        }

        var axis = new RoundedVector3d(AxisDirection).ScaledLength().High;
        var radius = 0d;
        var origin = new RoundedVector3d(AxisOrigin);
        foreach (var control in Profile.ControlPoints)
            radius = Math.Max(radius, (new RoundedVector3d(control) - origin).ScaledLength().High);

        var shift = default(RoundedInterval);
        var shiftRate = default(RoundedInterval);
        if (RadialLaw is { } law)
        {
            var offset = 0d;
            var slope = 0d;
            foreach (var value in law.Offsets)
                offset = Math.Max(offset, Math.Abs(value));
            foreach (var angle in law.Angles)
                slope = Math.Max(slope, law.GetOutgoingSlope(angle).Magnitude);
            var norm = new RoundedVector3d(law.Direction).ScaledLength();
            shift = norm * offset;
            shiftRate = norm * slope;
        }

        // Rodrigues' value and derivative bound the displacement, including
        // rounding in the normalized axis and the piecewise-linear radial law.
        var axisSquared = ((RoundedInterval)axis).Square();
        var speed = (1 + (RoundedInterval)axis + axisSquared) * (radius + shift)
            + (1 + (RoundedInterval)axis + 2 * axisSquared) * shiftRate
            + (RoundedInterval)Math.Abs(Pitch) * axis / Math.Tau;
        var angleLimit = ((RoundedInterval)Math.Max(Math.Abs(stations[0]), Math.Abs(stations[^1])) + angleChange).High;
        bound = (speed * angleChange + 2 * (RoundedInterval)BoundFormRoundoff(angleLimit)).High;
        return double.IsFinite(bound);
    }

    private static double BoundSpanDeviation(RoundedInterval width, double axialRate, double radialRate)
    {
        // Tangent is increasing on the small interval of quarter widths used by these spans.
        var tau = RoundedInterval.Outward(Math.Tan(width.Low / 4), Math.Tan(width.High / 4));
        if (!(tau.Low > 0 && tau.High <= 0.5))
            return double.PositiveInfinity;
        var axial = (RoundedInterval)axialRate * BoundLiftError(tau);
        var radial = radialRate > 0
            ? ((RoundedInterval)radialRate * width / 2) * BoundOffsetError(tau)
            : default;
        return SqrtInterval(axial.Square() + radial.Square()).High;
    }

    private static double BoundLiftError(RoundedInterval tau)
    {
        // At the maximum of the odd lift error x² = (K - 2) / (K + 2).
        // Use separate series for K - 2 and the error to avoid subtracting large terms.
        var tauSquared = tau.Square();
        var kappa = (RoundedInterval)4 * Alternating(tauSquared, tauSquared,
            static n => Reciprocal((2 * n + 1) * (2 * n + 3)));
        var xSquared = kappa / (4 + kappa);
        var x = SqrtInterval(xSquared);
        var series = Alternating(x * xSquared, xSquared,
            static n => (RoundedInterval)(2 * n + 2) * Reciprocal(2 * n + 3));
        return (kappa * x / (1 + xSquared) - (RoundedInterval)2 * series).Magnitude;
    }

    private static double BoundOffsetError(RoundedInterval tau)
    {
        var angleScale = AtanInterval(tau);
        var tauSquared = tau.Square();
        var left = ErrorSquared(0, 0);
        var right = ErrorSquared(1, 1);
        var lower = Math.Max(left.Low, right.Low);
        var intervals = new PriorityQueue<(double Start, double End), double>();
        Enqueue(0, 1);
        const int maxSplits = 4096;
        for (var i = 0; i < maxSplits && intervals.TryPeek(out var box, out var priority); i++)
        {
            var middle = (box.Start + box.End) / 2;
            if (-priority <= lower + 0.001 * Math.Abs(lower) || !(box.Start < middle && middle < box.End))
                return SqrtInterval(new(0, -priority)).High;
            intervals.Dequeue();
            lower = Math.Max(lower, ErrorSquared(middle, middle).Low);
            Enqueue(box.Start, middle);
            Enqueue(middle, box.End);
        }
        return intervals.TryPeek(out _, out var upper) ? SqrtInterval(new(0, -upper)).High : double.PositiveInfinity;

        void Enqueue(double from, double to)
        {
            var error = ErrorSquared(from, to);
            intervals.Enqueue((from, to), error.IsFinite ? -error.High : double.NegativeInfinity);
        }

        RoundedInterval ErrorSquared(double from, double to)
        {
            var fraction = new RoundedInterval(from, to);
            var x = fraction * tau;
            var scaledAngle = AtanInterval(x) / angleScale;
            var xx = x.Square();
            var denominator = 1 + xx;
            var ex = (fraction * (1 - tauSquared) - scaledAngle * (1 - xx)) / denominator;
            var ey = (tau * (1 + fraction.Square()) - (RoundedInterval)2 * x * scaledAngle) / denominator;
            return ex.Square() + ey.Square();
        }
    }

    private static RoundedInterval AtanInterval(RoundedInterval x)
    {
        var lower = Math.Max(0, x.Low);
        if (lower == x.High)
            return AtanPoint(lower);
        return new(AtanPoint(lower).Low, AtanPoint(x.High).High);
    }

    private static RoundedInterval AtanPoint(double x)
    {
        var arg = (RoundedInterval)x;
        return Alternating(arg, arg.Square(), static n => Reciprocal(2 * n + 1));
    }

    private static RoundedInterval Alternating(RoundedInterval power, RoundedInterval ratio,
        Func<int, RoundedInterval> coefficient)
    {
        var sum = default(RoundedInterval);
        var n = 0;
        for (; n < 64; n++)
        {
            var term = coefficient(n) * power;
            sum = n % 2 == 0 ? sum + term : sum - term;
            power *= ratio;
            if ((coefficient(n + 1) * power).Magnitude <= Math.Max(0, sum.Low) * 5.421010862427522e-20)
            {
                n++;
                break;
            }
        }
        // The first omitted term encloses the remainder since the magnitudes decrease.
        var remainder = (coefficient(n) * power).Magnitude;
        return sum + new RoundedInterval(-remainder, remainder);
    }

    private static RoundedInterval Reciprocal(int denominator) => ((RoundedInterval)1).TightDivide(denominator);

    private static RoundedInterval SqrtInterval(RoundedInterval value)
    {
        if (!value.IsFinite || value.High < 0)
            return new(0, double.PositiveInfinity);
        if (value.High == 0)
            return default;
        return new(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, value.Low)))),
            Math.BitIncrement(Math.Sqrt(value.High)));
    }
}
