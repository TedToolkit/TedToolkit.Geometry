// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Certifies the inside tangent-end section from SolidCore's blend/fillet_geom/tangent_end_rib.rs (#20421).

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static InnerStandoffTorusFit? FitInnerStandoffTorusEnd(TorusFaceLabel torus, Bounds2d angles,
        PlanarSurface3d plane, Bounds2d capDomain, double torusTolerance, double capAllowance, double capFormDebit,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(capFormDebit >= 0 && double.IsFinite(capFormDebit)) || !capDomain.IsValid)
            return null;
        var planeRoom = ((Interval)capAllowance).TightSubtract(capFormDebit).Low;
        try
        {
            if (TryCreateInnerStandoffTorusRib(torus, angles, plane, torusTolerance, planeRoom) is not { } rib)
                return null;
            return new TorusPlaneSection(torus, angles, plane, capDomain, torusTolerance)
                .FitCompensatedInnerEnd(rib, planeRoom, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    internal sealed record InnerStandoffTorusFit(SurfaceSplineForm Torus, TorusPlaneIntersectionCurve Rib, double LocusDeviationBound);

    private sealed partial class TorusPlaneSection
    {
        internal InnerStandoffTorusFit? FitCompensatedInnerEnd(InnerStandoffTorusRib rib, double planeRoom,
            CancellationToken cancellationToken)
        {
            const int maximumDepth = 13;
            const int maximumSpans = 512;
            var surface = _chart.Spline;
            if (surface is not { DegreeU: 2, DegreeV: 2 } || surface.Weights.IsEmpty ||
                !surface.KnotsU[..4].SequenceEqual(new double[] { 0, 0, 0, 1 }) ||
                !surface.KnotsV.SequenceEqual(new double[] { 0, 0, 0, 1, 1, 1 }) ||
                !_chart.ModeledDomain.TryIntersect(new(0, 0, 1, 1), out var active) ||
                !rib.TryEncloseParameters(new(1, 1), out var far, out _) || far.High >= active.U.Max)
                return null;

            var patch = new TorusPatch(0, 0, new(0, 0, 1, 1), active);
            // Bound actual represented derivatives over the rectangle that contains both loci.
            // Subrectangles keep the rational denominator enclosure away from zero.
            var testBounds = new Bounds2d(0, 0, active.U.Max, 1);
            var partials = new SurfaceDropBoundaryRepair(surface, testBounds, cancellationToken);
            var liftRates = default(Vector2d);
            for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
            {
                var a = new Interval(active.U.Evaluate(u / 4d), active.U.Evaluate((u + 1) / 4d));
                var b = new Interval(v / 4d, (v + 1) / 4d);
                if (!partials.TryBoundPartials(a, b, out var cell))
                    return null;
                liftRates = new(Math.Max(liftRates.X, cell.X), Math.Max(liftRates.Y, cell.Y));
            }

            var trace = new TorusSplineTrace();
            var locus = 0d;
            if (!ReadUv(0, out var first) || !ReadUv(1, out var last) || !Fit(0, 1, first, last, 0))
                return null;
            CommitTrace(trace);
            return _curves is [var curve] ? new(_chart, curve, locus) : null;

            bool ReadUv(double t, out (Point2d Uv, double RateU) station)
            {
                var read = rib.TryReadParameters(t, out var uv, out var rate);
                station = (uv, rate.X);
                return read;
            }

            bool Fit(double a, double b, (Point2d Uv, double RateU) left, (Point2d Uv, double RateU) right, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (trace.Breaks.Count > maximumSpans)
                    return false;
                var from = left.Uv;
                var to = right.Uv;
                var width = (b - a) / 3;
                Point2d[] uv = [from, new(from.X + width * left.RateU, a + width),
                    new(to.X - width * right.RateU, b - width), to];
                if (uv.All(point => active.Contains(point)) && uv[0].X < uv[1].X && uv[1].X < uv[2].X && uv[2].X < uv[3].X &&
                    TryBoundCompensatedTrimError(rib, new(a, b), uv, liftRates, out var trimError) && trimError <= _tolerance / 2 &&
                    ComposeTorusLift(trace, patch, uv) is { } lift && lift.PlaneBound <= planeRoom &&
                    ((Interval)lift.TorusBound).TightAdd(trimError).High <= _tolerance)
                {
                    var skip = trace.TorusUv.Count == 0 ? 0 : 1;
                    foreach (var point in uv.AsSpan(skip))
                        trace.TorusUv.Add(new(point.X, point.Y, 0));
                    trace.Spatial.AddRange(lift.Spatial.AsSpan(skip));
                    trace.PlaneUv.AddRange(lift.PlaneUv.AsSpan(skip));
                    trace.Weights.AddRange(lift.Weights.AsSpan(skip));
                    trace.Breaks.Add(b);
                    trace.PlaneBound = Math.Max(trace.PlaneBound, lift.PlaneBound);
                    trace.TorusBound = Math.Max(trace.TorusBound, lift.TorusBound);
                    locus = Math.Max(locus, ((Interval)lift.TorusBound).TightAdd(trimError).High);
                    return true;
                }
                var midpoint = a + (b - a) / 2;
                return depth < maximumDepth && a < midpoint && midpoint < b && ReadUv(midpoint, out var middle) &&
                    Fit(a, midpoint, left, middle, depth + 1) && Fit(midpoint, b, middle, right, depth + 1);
            }
        }

        private static bool TryBoundCompensatedTrimError(InnerStandoffTorusRib rib, ParameterInterval time,
            Point2d[] controls, Vector2d liftRates, out double distance)
        {
            distance = 0;
            Interval[] u = Array.ConvertAll(controls, point => (Interval)point.X);
            Interval[] t = [time.Min, time.Max];
            Interval[] rest = [((Interval)1).TightSubtract(time.Min), ((Interval)1).TightSubtract(time.Max)];
            var t2 = RoundedBernstein.Product(t, t);
            var w = RoundedBernstein.Product(t, rest);
            var q = new Interval[w.Length];
            var mRemainder = new Interval[w.Length];
            var qScale = InnerStandoffTorusRib.QuarterWeight.TightSubtract(1).TightMultiply(2);
            for (var i = 0; i < w.Length; i++)
            {
                w[i] = ((Interval)1).TightAdd(qScale.TightMultiply(w[i]));
                q[i] = ((Interval)rib.MinorRadius).TightAdd(rib.Standoff.TightMultiply(w[i]));
                mRemainder[i] = ((Interval)rib.MinorRadius).TightSubtract(rib.Standoff.TightMultiply(w[i]));
            }
            var lengthScale = rib.InnerRadius.TightMultiply(2);
            var m = RoundedBernstein.Product(t2, mRemainder);
            var raisedWeight = RoundedBernstein.Product(w, [1, 1, 1]);
            for (var i = 0; i < m.Length; i++)
                m[i] = m[i].TightAdd(lengthScale.TightMultiply(raisedWeight[i]));

            var h = InnerStandoffTorusRib.HalfAngleTangent;
            var k = ((Interval)1).TightAdd(h.Square()).TightDivide(h.TightMultiply(2));
            var complement = Array.ConvertAll(u, value => k.TightSubtract(h.TightMultiply(value)));
            var minimumM = m.Min(value => value.Low);
            if (!(minimumM > 0 && k.TightSubtract(h).Low > 0))
                return false;

            // The rational half-angle equation is U^2 M - (k-h U)^2 t^2 Q = 0,
            // after clearing W. Cancel the exact t^2 in the first span before bounding its residual.
            var factored = time.Min == 0;
            Interval[] fit;
            Interval[] rhs;
            double exactMin;
            if (factored)
            {
                if (u[0] != default)
                    return false;
                fit = [u[1].TightMultiply(3).TightDivide(time.Max),
                    u[2].TightMultiply(1.5).TightDivide(time.Max), u[3].TightDivide(time.Max)];
                rhs = q;
                var rootSquare = ((Interval)q.Min(value => value.Low)).TightDivide(m.Max(value => value.High));
                if (!(rootSquare.Low > 0))
                    return false;
                var j = Math.BitDecrement(Math.Sqrt(rootSquare.Low));
                // k*J/(1+h*t*J) is increasing in J>0; its smallest bound uses J's lower bound.
                exactMin = k.TightMultiply(j).TightDivide(((Interval)1).TightAdd(h.TightMultiply(time.Max).TightMultiply(j))).Low;
            }
            else
            {
                fit = u;
                rhs = RoundedBernstein.Product(t2, q);
                if (!rib.TryEncloseParameters(new(time.Min, time.Max), out var exact, out _))
                    return false;
                exactMin = exact.Low;
            }
            var left = RoundedBernstein.Product(RoundedBernstein.Product(fit, fit), m);
            var right = RoundedBernstein.Product(RoundedBernstein.Product(complement, complement), rhs);
            var residual = 0d;
            for (var i = 0; i < left.Length; i++)
                residual = Math.Max(residual, left[i].TightSubtract(right[i]).Magnitude);

            // The derivative of the cleared equation along the segment between the two roots
            // is at least 2*M*min(Ufit,Uexact) (or the same expression in U/t on the first span).
            var minimum = Math.Min(exactMin, fit.Min(value => value.Low));
            var slope = ((Interval)minimum).TightMultiply(minimumM).TightMultiply(2).Low;
            if (!(slope > 0))
                return false;
            var uError = ((Interval)residual).TightDivide(slope).TightMultiply(factored ? time.Max : 1);
            var vError = 0d;
            for (var i = 0; i < controls.Length; i++)
            {
                var reference = ((Interval)time.Min).TightMultiply(3 - i).TightAdd(((Interval)time.Max).TightMultiply(i)).TightDivide(3);
                vError = Math.Max(vError, reference.TightSubtract(controls[i].Y).Magnitude);
            }
            distance = uError.TightMultiply(liftRates.X).TightAdd(((Interval)vError).TightMultiply(liftRates.Y)).High;
            return double.IsFinite(distance);
        }
    }
}
