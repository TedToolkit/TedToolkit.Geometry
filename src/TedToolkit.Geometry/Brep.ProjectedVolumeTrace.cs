// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the volume-strip difference and bounded trim integration in mass/enclosure.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static RoundedSplineControl[] RestrictVolumeBezier(RoundedSplineControl[] controls, ParameterInterval source,
        ParameterInterval target)
    {
        Span<double> knots = stackalloc double[2 * controls.Length];
        knots[..controls.Length].Fill(source.Min);
        knots[controls.Length..].Fill(source.Max);
        return BSplineSurface.ExtractAxis(controls, controls.Length, 1, 0, knots, target.Min, target.Max, alongU: true);
    }

    private sealed class ProjectedVolumeTrace(RoundedSplineControl[] net, Interval[][] numerator, Interval[] weights, Interval weightRange,
        RoundedVector3d start, RoundedVector3d end, Interval speed, RoundedVector3d hull, bool alternatives)
    {
        private readonly Interval[][] _numerator = numerator;
        private readonly Interval[] _weights = weights;
        private readonly Interval _weightRange = weightRange;
        private readonly RoundedSplineControl[] _net = net;
        internal RoundedVector3d Start { get; } = start;
        internal RoundedVector3d End { get; } = end;
        internal Interval Speed => speed.High;
        internal double Height => hull.Z.Magnitude;
        internal RoundedVector3d Hull => hull;

        internal static bool TryCreate(RoundedSplineControl[]? net, [NotNullWhen(true)] out ProjectedVolumeTrace? trace,
            bool alternatives = false)
        {
            trace = null;
            if (net is not { Length: >= 2 })
                return false;
            var weights = Array.ConvertAll(net, control => control.Weight);
            var range = Range(weights);
            if (!(range.Low > 0 && range.IsFinite))
                return false;
            var hullX = EmptyInterval;
            var hullY = EmptyInterval;
            var hullZ = EmptyInterval;
            foreach (var point in net)
            {
                var p = point.Project();
                hullX = hullX.Hull(p.X);
                hullY = hullY.Hull(p.Y);
                hullZ = hullZ.Hull(p.Z);
            }
            Interval[][] positions = [Array.ConvertAll(net, p => p.X), Array.ConvertAll(net, p => p.Y), Array.ConvertAll(net, p => p.Z)];
            var slopes = Derivative(weights);
            var speed = new RoundedVector3d(SpeedComponent(positions[0]), SpeedComponent(positions[1]),
                SpeedComponent(positions[2])).Length();
            var hull = new RoundedVector3d(hullX, hullY, hullZ);
            if (!(speed.IsFinite && hull.IsFinite))
                return false;
            trace = new(net, positions, weights, range, net[0].Project(), net[^1].Project(), speed, hull, alternatives);
            return true;

            Interval SpeedComponent(Interval[] component) =>
                Range(ProductDifference(Derivative(component), weights, component, slopes)).TightDivide(range.Square());
        }

        internal ProjectedVolumeTrace? Restrict(ParameterInterval source, ParameterInterval target)
        {
            if (source == target)
                return this;
            var part = RestrictVolumeBezier(_net, source, target);
            return TryCreate(part, out var trace, alternatives) ? trace : null;
        }

        private Interval DistanceBounds(ProjectedVolumeTrace other)
        {
            var denominator = _weightRange.TightMultiply(other._weightRange);
            return new RoundedVector3d(Component(0), Component(1), Component(2)).Length();

            Interval Component(int axis) => Range(ProductDifference(_numerator[axis], other._weights,
                other._numerator[axis], _weights)).TightDivide(denominator);
        }

        internal Interval StripAllowance(ProjectedVolumeTrace other, BrepMomentPowers powers)
        {
            // A strip's tangents are the gap vector and the convex blend of the
            // two trace derivatives. Integrating the blend gives the mean speed.
            var weight = powers.IsVolume
                ? new Interval(Math.Max(LeastHeight, other.LeastHeight), Math.Max(Height, other.Height))
                : new Interval(Math.Max(LeastMagnitude(powers.ReadPrimitive(hull)), LeastMagnitude(powers.ReadPrimitive(other.Hull))),
                    powers.ReadPrimitive(HullProjectedPoints(hull, other.Hull)).Magnitude);
            var allowance = weight.TightMultiply(DistanceBounds(other))
                .TightMultiply(speed.TightAdd(other.SpeedBounds)).TightDivide(2);
            return new(Math.Max(0, allowance.Low), allowance.High);

            static double LeastMagnitude(Interval value) => Math.Max(0, Math.Max(value.Low, -value.High));
        }

        private double LeastHeight => Math.Max(0, Math.Max(hull.Z.Low, -hull.Z.High));
        private Interval SpeedBounds => speed;

        internal Interval ProjectedArea()
        {
            var x = _numerator[0];
            var y = _numerator[1];
            var controls = new RoundedSplineControl[_weights.Length];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(x[i], y[i], 0, _weights[i]);
            // On a knot bracket, the coefficients can switch between branches.
            // The pointwise Bernstein bound integrates each positive basis term separately.
            return UvLoopArea.EncloseBezierArc(controls, remainingDepth: alternatives ? 0 : 7, useCenteredBound: !alternatives);
        }

        internal static Interval ParameterVariation(RoundedSplineControl[] uv)
        {
            var u = Array.ConvertAll(uv, control => control.X);
            var w = Array.ConvertAll(uv, control => control.Weight);
            return Range(ProductDifference(Derivative(u), w, u, Derivative(w))).TightDivide(Range(w).Square()).Magnitude;
        }

        private static Interval[] Derivative(Interval[] controls)
        {
            var degree = controls.Length - 1;
            var result = new Interval[degree];
            for (var i = 0; i < result.Length; i++)
                result[i] = controls[i + 1].TightSubtract(controls[i]).TightMultiply(degree);
            return result;
        }

        private static Interval[] ProductDifference(Interval[] a, Interval[] b, Interval[] c, Interval[] d)
        {
            var first = RoundedBernstein.Product(a, b);
            var second = RoundedBernstein.Product(c, d);
            for (var i = 0; i < first.Length; i++)
                first[i] = first[i].TightSubtract(second[i]);
            return first;
        }

        private static Interval Range(ReadOnlySpan<Interval> coefficients)
        {
            var result = EmptyInterval;
            foreach (var coefficient in coefficients)
                result = result.Hull(coefficient);
            return result;
        }

        private static Interval EmptyInterval => new(double.PositiveInfinity, double.NegativeInfinity);
    }
}
