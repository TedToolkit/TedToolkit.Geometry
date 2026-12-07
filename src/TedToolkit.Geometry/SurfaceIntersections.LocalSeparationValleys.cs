// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts convex valley classification and tangent sweeps from ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryTraceLocalValley(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            Vector3d direction, double resolution, double roundoff, CancellationToken cancellationToken)
        {
            return TryAcross(SurfaceParameterAxis.U) || TryAcross(SurfaceParameterAxis.V);

            bool TryAcross(SurfaceParameterAxis across)
            {
                var acrossU = across == SurfaceParameterAxis.U;
                var sweep = acrossU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
                var range = new ParameterInterval(LocalGrowth / LocalWindow.Width, (1 + LocalGrowth) / LocalWindow.Width);
                var p = acrossU ? field.Series.Distance.Restrict(UnitSquare.U, range) : field.Series.Distance.Restrict(range, UnitSquare.V);
                var domain = acrossU ? LocalWindow.WithV(UnitSquare.V) : LocalWindow.WithU(UnitSquare.U);
                var axis = acrossU ? domain.U : domain.V;
                var slope = p.Differentiate(across);
                var curvature = slope.Differentiate(across);
                var (low, high) = curvature.CoefficientBounds;
                var sign = low > 0 ? 1 : -1;
                var minimum = Math.Max(low, -high) / (axis.Length * axis.Length) - field.HessianError;
                if (!(minimum > 0))
                    return false;
                var edgeError = field.GradientError * axis.Length;
                var speed = ReadDerivative(a, acrossU).Size;
                if (!(speed > 0 && double.IsFinite(speed)))
                    return false;
                var limit = .5 * minimum * (resolution / speed) * (resolution / speed);
                var cross = slope.Differentiate(sweep).MaximumAbsoluteCoefficient / axis.Length + field.HessianError;
                var speedAlong = ReadDerivative(a, !acrossU).Size + speed * cross / minimum;
                if (!double.IsFinite(speedAlong))
                    return false;
                var budget = 80;
                var start = _segments.Count;
                var junctionStart = _localJunctions.Count;
                var accepted = false;
                try
                {
                    accepted = Resolve(UnitSquare.U);
                    return accepted;
                }
                finally
                {
                    if (!accepted)
                    {
                        _segments.RemoveRange(start, _segments.Count - start);
                        _localJunctions.RemoveRange(junctionStart, _localJunctions.Count - junctionStart);
                    }
                }

                bool Resolve(ParameterInterval station)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (--budget == 0)
                        return false;
                    var patch = RestrictSweep(p, station);
                    var active = acrossU ? patch.Restrict(range, UnitSquare.V) : patch.Restrict(UnitSquare.U, range);
                    var (min, max) = active.CoefficientBounds;
                    if (sign > 0 ? min > field.DistanceError : max < -field.DistanceError)
                        return true;

                    var derivative = RestrictSweep(slope, station);
                    if (derivative.GetIsoparametricCoefficients(across, 0).Any(x => sign * x >= -edgeError) ||
                        derivative.GetIsoparametricCoefficients(across, 1).Any(x => sign * x <= edgeError))
                    {
                        // Where the derivative root leaves the chart, keep narrowing the swept range until
                        // the remaining box is separated or the continued chart brackets the valley.
                        return station.Length * speedAlong > resolution &&
                            Resolve(new(station.Min, station.Midpoint)) && Resolve(new(station.Midpoint, station.Max));
                    }
                    var sectionDomain = acrossU ? domain.WithV(station) : domain.WithU(station);
                    var valley = new SplineImplicitSection(derivative, RestrictSweep(curvature, station),
                        sectionDomain, sweep, UnitSquare.U, null, isTangent: true);
                    var bounds = new LocalValleyBounds(patch, derivative, sectionDomain, acrossU, sign, minimum, field);
                    var kind = bounds.Classify(valley, limit, roundoff, cancellationToken);
                    return kind switch
                    {
                        LocalValleyKind.Separated => true,
                        LocalValleyKind.Tangent => TryEmitLocalValley(a, b, field, bounds, valley, direction, speedAlong, resolution, cancellationToken),
                        LocalValleyKind.Split => TryEmitSplitValley(a, b, field, bounds, valley, direction, speedAlong,
                            resolution, roundoff, cancellationToken),
                        _ => false,
                    };
                }

                BernsteinSurfacePolynomial RestrictSweep(BernsteinSurfacePolynomial f, ParameterInterval station) =>
                    acrossU ? f.Restrict(UnitSquare.U, station) : f.Restrict(station, UnitSquare.V);
            }
        }

        private sealed class LocalValleyBounds(BernsteinSurfacePolynomial p, BernsteinSurfacePolynomial slope,
            Bounds2d domain, bool acrossU, int sign, double minimum, SplineLocalSeparationField field)
        {
            internal bool AcrossU { get; } = acrossU;
            internal int Sign { get; } = sign;
            internal double Minimum { get; } = minimum;
            internal ParameterInterval Across => AcrossU ? domain.U : domain.V;

            internal LocalValleyKind Classify(SplineImplicitSection valley, double limit, double roundoff, CancellationToken cancellationToken)
            {
                var range = valley.SweepInterval;
                var from = valley.Evaluate(range.Min);
                var to = valley.Evaluate(range.Max);
                var middle = valley.Evaluate(range.Midpoint);
                double[] values = [Value(from), Value(middle), Value(to)];
                var clear = Math.Max(roundoff, 4 * field.DistanceError);
                if (values.Max() <= clear && values.Min() < -limit && Prove(LocalValleyKind.Split))
                    return LocalValleyKind.Split;
                if (values.All(x => Math.Abs(x) + field.DistanceError <= limit) && Prove(LocalValleyKind.Tangent))
                    return LocalValleyKind.Tangent;
                return values.All(x => x > limit) && Prove(LocalValleyKind.Separated) ? LocalValleyKind.Separated : LocalValleyKind.Unresolved;

                double Value(Point2d uv)
                {
                    var t = Unit(uv);
                    return Sign * p.Evaluate(t.X, t.Y);
                }

                bool Prove(LocalValleyKind kind)
                {
                    var work = new Stack<(double Low, Point2d A, double High, Point2d B)>();
                    work.Push((range.Min, from, range.Max, to));
                    var budget = 128;
                    while (work.TryPop(out var chord))
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var (lower, upper) = MinimumBand(chord.A, chord.B);
                        var proved = kind switch
                        {
                            LocalValleyKind.Split => upper <= clear,
                            LocalValleyKind.Tangent => lower >= -limit && upper <= limit,
                            _ => lower > limit,
                        };
                        if (proved)
                            continue;
                        if (--budget == 0)
                            return false;
                        var station = double.Lerp(chord.Low, chord.High, .5);
                        var uv = valley.Evaluate(station);
                        work.Push((station, uv, chord.High, chord.B));
                        work.Push((chord.Low, chord.A, station, uv));
                    }
                    return true;
                }
            }

            internal (double Lower, double Upper) MinimumBand(Point2d from, Point2d to)
            {
                var a = Unit(from);
                var b = Unit(to);
                var g = p.GetSegmentCoefficients(a, b);
                var d = SlopeBound(a, b);
                return (g.Min(x => Sign * x) - field.DistanceError - d * (d / (2 * Minimum)),
                    g.Max(x => Sign * x) + field.DistanceError);
            }

            internal Bounds2d EncloseBranch(Point2d from, Point2d to, Point2d valleyFrom, Point2d valleyTo, bool lower)
            {
                var (low, high) = MinimumBand(valleyFrom, valleyTo);
                var tolerance = Math.Sqrt(Math.Max(0, -2 * low / Minimum));
                var limits = EncloseRoots(valleyFrom, valleyTo);
                var section = AcrossU ? limits.U : limits.V;
                var estimate = lower ? new ParameterInterval(Across.Clamp(section.Min - tolerance), section.Max)
                    : new ParameterInterval(section.Min, Across.Clamp(section.Max + tolerance));
                var a = Unit(from);
                var b = Unit(to);
                var coefficients = slope.GetSegmentCoefficients(a, b);
                var factor = lower ? -Sign : Sign;
                var chordSlope = coefficients.Min(x => factor * x) / Across.Length - field.GradientError;
                var rootSlope = Math.Sqrt(Math.Max(0, -2 * high * Minimum));
                var linear = Math.Min(chordSlope, rootSlope);
                if (linear > 0)
                {
                    // Both the chord and the true root lie on the same monotone flank of the valley.
                    var error = (p.GetSegmentCoefficients(a, b).Max(static x => Math.Abs(x)) + field.DistanceError) / linear;
                    var x = AcrossU ? from.X : from.Y;
                    var y = AcrossU ? to.X : to.Y;
                    var lo = Math.Max(estimate.Min, Math.Min(x, y) - error);
                    var hi = Math.Min(estimate.Max, Math.Max(x, y) + error);
                    if (hi >= lo)
                        estimate = new(lo, hi);
                }
                return AcrossU ? limits.WithU(estimate) : limits.WithV(estimate);
            }

            internal Bounds2d EncloseRoots(Point2d from, Point2d to)
            {
                var reach = SlopeBound(Unit(from), Unit(to)) / Minimum;
                var a = AcrossU ? from.X : from.Y;
                var b = AcrossU ? to.X : to.Y;
                var interval = new ParameterInterval(Across.Clamp(Math.Min(a, b) - reach), Across.Clamp(Math.Max(a, b) + reach));
                return AcrossU ? new Bounds2d(interval.Min, from.Y, interval.Max, to.Y)
                    : new Bounds2d(from.X, interval.Min, to.X, interval.Max);
            }

            private Point2d Unit(Point2d p) => new(Math.Clamp((p.X - domain.Min.X) / domain.Width, 0, 1),
                Math.Clamp((p.Y - domain.Min.Y) / domain.Height, 0, 1));

            // Convexity bounds the distance from a chord sample to the true derivative root.
            private double SlopeBound(Point2d from, Point2d to) =>
                slope.GetSegmentCoefficients(from, to).Max(static x => Math.Abs(x)) / Across.Length + field.GradientError;
        }

        private enum LocalValleyKind { Unresolved, Tangent, Separated, Split }
    }
}
