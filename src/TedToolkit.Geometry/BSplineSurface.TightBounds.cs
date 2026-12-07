// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the six directional supports and bilinear path of SmSurface::CalculateTightBoundingBox in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Calculates a tight axis-aligned enclosure of the spline surface over a closed UV rectangle.</summary>
    /// <param name="domain">The closed UV rectangle, or null for the active surface domain.</param>
    /// <param name="tolerance">The finite nonnegative excess allowed per face in model units, subject to floating-point roundoff.</param>
    /// <returns>The bounds of the clipped surface in the world axes.</returns>
    /// <remarks>Zero requests the numerical precision of the normalized support search. The box includes the interior and boundary.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The domain or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The requested enclosure cannot be resolved within double precision.</exception>
    public Bounds3d GetTightBounds(Bounds2d? domain = null, double tolerance = 0)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        var min = rectangle.Min;
        var max = rectangle.Max;
        if (min == max)
            return new(Evaluate(min.X, min.Y));
        if (_controlPoints.Length == 4)
        {
            // Clipping a rational bilinear patch preserves degree and gives the four corner controls.
            return new Bounds3d(Evaluate(min.X, min.Y), Evaluate(max.X, max.Y))
                .Include(Evaluate(min.X, max.Y)).Include(Evaluate(max.X, min.Y));
        }

        var uSpans = ReadSpans(_knotsU, DegreeU, rectangle.U);
        var vSpans = ReadSpans(_knotsV, DegreeV, rectangle.V);
        return new(BoundAxis(new(1, 0, 0)), BoundAxis(new(0, 1, 0)), BoundAxis(new(0, 0, 1)));

        ParameterInterval BoundAxis(Vector3d axis)
        {
            var worldMin = double.PositiveInfinity;
            var worldMax = double.NegativeInfinity;
            foreach (var control in _controlPoints)
            {
                var value = control.OffsetFrom(default).Dot(axis);
                worldMin = Math.Min(worldMin, value);
                worldMax = Math.Max(worldMax, value);
            }
            if (worldMin == worldMax)
                return new(worldMin);

            var origin = _controlPoints[0];
            var anchor = ScaledNumber.From(origin.OffsetFrom(default).Dot(axis));
            var (coordinates, shift) = ReadDirectionalCoordinates(origin, axis);
            var numericSlack = 64 * DropRoundoff * (DegreeU + DegreeV + 2);
            var slack = Math.Max(Math.ScaleB(tolerance, -(int)shift), 16 * numericSlack);
            var pending = new Stack<BoundsCell>();
            var sampleMin = double.PositiveInfinity;
            var sampleMax = double.NegativeInfinity;
            foreach (var (u, spanU) in uSpans)
                foreach (var (v, spanV) in vSpans)
                {
                    var patch = CreateDropPatch(new(u, v), spanU, spanV, default, 1, coordinates);
                    var (constantU, constantV) = patch.GetIndependentDirectionalAxes();
                    var splitU = u.Length > 0 && !constantU;
                    var splitV = v.Length > 0 && !constantV;
                    var samples = BoundsSamples.Empty;
                    Sample(patch, .5, .5, ref samples);
                    if (u.Length > 0)
                    {
                        SampleEdge(patch, alongU: true, upper: false, ref samples);
                        if (v.Length > 0)
                            SampleEdge(patch, alongU: true, upper: true, ref samples);
                    }
                    if (v.Length > 0)
                    {
                        SampleEdge(patch, alongU: false, upper: false, ref samples);
                        if (u.Length > 0)
                            SampleEdge(patch, alongU: false, upper: true, ref samples);
                    }
                    pending.Push(new(patch, splitU, splitV, 0, 0, samples));
                }

            var enclosureMin = sampleMin;
            var enclosureMax = sampleMax;
            var budget = 200_000;
            while (pending.TryPop(out var cell))
            {
                if (budget-- == 0)
                    throw new ArithmeticException("The tight surface bounds did not resolve within the subdivision budget.");
                var range = cell.Patch.SignedControlRange();
                var lower = sampleMin - slack;
                var upper = sampleMax + slack;
                var lowerEnclosed = range.Min >= lower || cell.Patch.ConfirmsSignedUpperBound(-lower, -1, cell.Samples.Minimum.Uv);
                var upperEnclosed = range.Max <= upper || cell.Patch.ConfirmsSignedUpperBound(upper, 1, cell.Samples.Maximum.Uv);
                if (lowerEnclosed && upperEnclosed)
                {
                    enclosureMin = Math.Min(enclosureMin, Math.Max(range.Min, lower));
                    enclosureMax = Math.Max(enclosureMax, Math.Min(range.Max, upper));
                    continue;
                }
                if (!cell.SplitU && !cell.SplitV || cell.DepthU + cell.DepthV >= 100)
                    throw new ArithmeticException("The tight surface bounds could not separate a support from its control enclosure.");
                var alongU = cell.SplitU && (!cell.SplitV || cell.DepthU <= cell.DepthV);
                var (first, second) = cell.Patch.Bisect(alongU);
                var children = cell with { DepthU = cell.DepthU + (alongU ? 1 : 0), DepthV = cell.DepthV + (alongU ? 0 : 1) };
                pending.Push(children with { Patch = second, Samples = ChildSamples(second, cell.Samples, alongU, secondHalf: true) });
                pending.Push(children with { Patch = first, Samples = ChildSamples(first, cell.Samples, alongU, secondHalf: false) });
            }

            var lowerBound = Math.Max(worldMin, Math.BitDecrement(Restore(enclosureMin - numericSlack)));
            var upperBound = Math.Min(worldMax, Math.BitIncrement(Restore(enclosureMax + numericSlack)));
            return new(lowerBound, upperBound);

            double Restore(double value)
            {
                var scaled = ScaledNumber.From(value);
                return anchor.Add(new ScaledNumber(scaled.Significand, scaled.Exponent + shift)).ToDouble();
            }

            BoundsSamples ChildSamples(DropPatch patch, BoundsSamples parent, bool alongU, bool secondHalf)
            {
                var samples = BoundsSamples.Empty;
                Sample(patch, .5, .5, ref samples);
                Carry(parent.Minimum.Uv);
                if (parent.Maximum.Uv != parent.Minimum.Uv)
                    Carry(parent.Maximum.Uv);
                return samples;

                void Carry(Point2d uv)
                {
                    var parameter = alongU ? uv.X : uv.Y;
                    var local = 2 * parameter - (secondHalf ? 1 : 0);
                    if (local >= 0 && local <= 1)
                        Sample(patch, alongU ? local : uv.X, alongU ? uv.Y : local, ref samples);
                }
            }

            void Sample(DropPatch patch, double u, double v, ref BoundsSamples samples)
            {
                var value = patch.Evaluate(u, v).Point.X;
                if (!double.IsFinite(value))
                    throw new ArithmeticException("A normalized surface support is nonfinite.");
                sampleMin = Math.Min(sampleMin, value);
                sampleMax = Math.Max(sampleMax, value);
                if (value < samples.Minimum.Value)
                    samples.Minimum = new(value, new(u, v));
                if (value > samples.Maximum.Value)
                    samples.Maximum = new(value, new(u, v));
            }

            void SampleEdge(DropPatch patch, bool alongU, bool upper, ref BoundsSamples samples)
            {
                foreach (var interval in patch.FindDirectionalEdgeCandidates(alongU, upper))
                {
                    var fixedParameter = upper ? 1d : 0d;
                    Sample(patch, alongU ? interval.Min : fixedParameter, alongU ? fixedParameter : interval.Min, ref samples);
                }
            }
        }
    }

    private readonly record struct BoundsCell(DropPatch Patch, bool SplitU, bool SplitV, int DepthU, int DepthV, BoundsSamples Samples);
    private readonly record struct BoundsWitness(double Value, Point2d Uv);
    private record struct BoundsSamples(BoundsWitness Minimum, BoundsWitness Maximum)
    {
        public static BoundsSamples Empty => new(new(double.PositiveInfinity, default), new(double.NegativeInfinity, default));
    }

    private sealed partial class DropPatch
    {
        public DropRange SignedControlRange()
        {
            var range = DropRange.Empty;
            foreach (var control in controls)
                range = range.Include(control.Point.X);
            return range;
        }

        public bool ConfirmsSignedUpperBound(double bound, int sign, Point2d at)
        {
            var size = 3 * (degreeU + degreeV + 2);
            Span<double> rows = size <= 192 ? stackalloc double[size] : new double[size];
            Span<double> coefficients = controls.Length <= 128 ? stackalloc double[controls.Length] : new double[controls.Length];
            var countU = degreeU + 1;
            var basisU = rows[..(3 * countU)];
            var basisV = rows[(3 * countU)..];
            FillBernstein(at.X, degreeU, basisU);
            FillBernstein(at.Y, degreeV, basisV);
            double value = 0, u = 0, v = 0, magnitude = 0;
            for (var i = 0; i <= degreeU; i++)
                for (var j = 0; j <= degreeV; j++)
                {
                    var index = i * CountV + j;
                    var control = controls[index];
                    var coefficient = Math.FusedMultiplyAdd(-bound, control.Weight, sign * control.Numerator.X);
                    coefficients[index] = coefficient;
                    value += coefficient * basisU[i] * basisV[j];
                    u += coefficient * basisU[countU + i] * basisV[j];
                    v += coefficient * basisU[i] * basisV[CountV + j];
                    magnitude = Math.Max(magnitude, Math.Abs(bound * control.Weight) + Math.Abs(control.Numerator.X));
                }

            // A rational Q/W reaches the bound only where the polynomial F = Q - bound*W reaches zero.
            // Bound the largest Hessian eigenvalue of F over the whole cell, then apply Taylor's inequality
            // about the best sample. This can certify a maximum along a ridge without isolating its parameters.
            var uu = UpperSecondDerivative(coefficients, degreeU, CountV, CountV, 1);
            var vv = UpperSecondDerivative(coefficients, degreeV, countU, 1, CountV);
            var mixed = 0d;
            for (var i = 0; i < degreeU; i++)
                for (var j = 0; j < degreeV; j++)
                {
                    var k = i * CountV + j;
                    var delta = (coefficients[k + CountV + 1] - coefficients[k + CountV]) -
                                (coefficients[k + 1] - coefficients[k]);
                    mixed = Math.Max(mixed, Math.Abs(delta));
                }
            mixed *= (double)degreeU * degreeV;
            var curvature = .5 * (uu + vv) + double.Hypot(.5 * (uu - vv), mixed);
            var error = 32 * DropRoundoff * (degreeU + degreeV + 2d) * (degreeU + degreeV + 2d) * magnitude;
            var radiusU = Math.Max(at.X, 1 - at.X);
            var radiusV = Math.Max(at.Y, 1 - at.Y);
            var linear = Math.Max(-u * at.X, u * (1 - at.X)) + Math.Max(-v * at.Y, v * (1 - at.Y));
            return value + linear + .5 * (radiusU * radiusU + radiusV * radiusV) * Math.Max(0, curvature) + error <= 0;
        }

        private static double UpperSecondDerivative(ReadOnlySpan<double> coefficients, int degree, int lines, int stride, int lineStride)
        {
            if (degree < 2)
                return 0;
            var upper = double.NegativeInfinity;
            for (var line = 0; line < lines; line++)
                for (var i = 0; i < degree - 1; i++)
                {
                    var k = line * lineStride + i * stride;
                    var difference = (coefficients[k + 2 * stride] - coefficients[k + stride]) -
                                     (coefficients[k + stride] - coefficients[k]);
                    upper = Math.Max(upper, difference);
                }
            return (double)degree * (degree - 1) * upper;
        }
    }
}
