// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts compute_constants, FindCurveDistanceExtrema and bezier_polygon in curve/curve_cache.rs.

namespace TedToolkit.Geometry;

public static partial class CurveSubdivisions
{
    private readonly record struct SpanMetrics(double ChordLength, double ChordHeight, double TurningAngle,
        double OffAxis, double ApproximationError, bool IsNull)
    {
        public bool Passes(double width, double maxStep, CurveSubdivisionOptions options) =>
            TurningAngle <= Math.PI / 2 && width <= maxStep &&
            (options.ChordHeightTolerance == 0 || ChordHeight <= options.ChordHeightTolerance) &&
            (options.TurningAngleTolerance == 0 || TurningAngle <= options.TurningAngleTolerance) &&
            (options.OffAxisTolerance == 0 || OffAxis <= options.OffAxisTolerance) &&
            (options.MaximumChordLength == 0 || ChordLength <= options.MaximumChordLength) &&
            ApproximationError <= options.ApproximationTolerance;
    }

    private static SpanMetrics MeasureSpan(ICurve3d source, BSplineCurve span, ParameterInterval range,
        CurveSubdivisionOptions options, bool exact)
    {
        var points = span.ControlPoints;
        var start = points[0];
        var chord = points[^1].OffsetFrom(start);
        var length = chord.Length;
        if (!double.IsFinite(length))
            throw new ArithmeticException("The control polygon exceeds the finite range.");
        if (options.MaximumChordLength != 0 && length > options.MaximumChordLength)
            return new(length, 0, 0, 0, 0, false);

        for (var i = points.Length - 2; i > 0 && chord.Length < Line3d.EffectiveZero; i--)
            chord = points[i].OffsetFrom(start);
        if (chord.Length < Line3d.EffectiveZero)
        {
            var error = exact ? 0 : SampleApproximationError(source, span, range, options.ApproximationTolerance);
            return new(length, 0, 0, 0, error, error <= options.ApproximationTolerance);
        }
        if (!chord.TryNormalizeDirection(out var axis))
            throw new ArithmeticException("The chord direction exceeds the finite range.");

        var hull = new Bounds3d(start);
        var height = 0d;
        var angle = 0d;
        var last = default(Vector3d);
        for (var i = 1; i < points.Length; i++)
        {
            var point = points[i];
            if (options.OffAxisTolerance != 0)
            {
                hull = hull.Include(point);
                var size = hull.Max.OffsetFrom(hull.Min);
                var offAxis = Math.Max(Math.Min(size.X, size.Y), Math.Min(Math.Max(size.X, size.Y), size.Z));
                if (offAxis > options.OffAxisTolerance)
                    return new(length, 0, 0, offAxis, 0, false);
            }

            height = Math.Max(height, point.OffsetFrom(start).Cross(axis).Length);
            if (options.ChordHeightTolerance != 0 && height > options.ChordHeightTolerance)
                return new(length, height, 0, 0, 0, false);
            var edge = point.OffsetFrom(points[i - 1]);
            if (edge.Length < Line3d.EffectiveZero * (1 + point.MaximumMagnitude))
                continue;
            if (!edge.TryNormalizeDirection(out var direction))
                throw new ArithmeticException("A control polygon edge exceeds the finite range.");
            if (last != default)
                angle += Math.Acos(Math.Clamp(last.Dot(direction), -1, 1));
            if (options.TurningAngleTolerance != 0 && angle > options.TurningAngleTolerance)
                return new(length, 0, angle, 0, 0, false);
            last = direction;
        }

        var approximation = exact ? 0 : SampleApproximationError(source, span, range, options.ApproximationTolerance);
        return new(length, height, angle, 0, approximation, false);
    }

    private static double SampleApproximationError(ICurve3d source, BSplineCurve span, ParameterInterval range, double tolerance)
    {
        const int stepCount = 20;
        var best = 0d;
        var previousParameter = range.Min;
        var previousDerivative = 0d;
        for (var i = 0; i <= stepCount; i++)
        {
            var parameter = range.Evaluate(i / (double)stepCount);
            var (distance, derivative) = Measure(parameter, i == stepCount ? SplineKnotSide.Left : SplineKnotSide.Right);
            best = Math.Max(best, distance);
            if (best > tolerance)
                return best;

            if (previousDerivative > 0 && derivative < 0)
            {
                var low = previousParameter;
                var high = parameter;
                for (var j = 0; j < 32; j++)
                {
                    var middle = double.Lerp(low, high, .5);
                    if (!(low < middle && middle < high))
                        break;
                    var sample = Measure(middle, SplineKnotSide.Right);
                    best = Math.Max(best, sample.Distance);
                    if (best > tolerance)
                        return best;
                    if (sample.Derivative > 0)
                        low = middle;
                    else
                        high = middle;
                }
            }
            previousDerivative = derivative;
            previousParameter = parameter;
        }
        return best;

        (double Distance, double Derivative) Measure(double parameter, SplineKnotSide side)
        {
            var a = source.EvaluateJet(parameter, side);
            var b = span.EvaluateJet(parameter, side);
            var delta = b.Position.OffsetFrom(a.Position);
            var distance = delta.Length;
            var derivative = delta.Dot(b.FirstDerivative.Subtract(a.FirstDerivative));
            if (!double.IsFinite(distance) || !double.IsFinite(derivative))
                throw new ArithmeticException("The curve approximation error exceeds the finite range.");
            return (distance, derivative);
        }
    }

    private static double CombinedChordHeight(List<CurveSubdivisionData> spans, int first, int last, Point3d start, Point3d end)
    {
        var chord = end.OffsetFrom(start);
        var axis = chord.Length < MinimumSplitWidth || !chord.TryNormalizeDirection(out var unit) ? new Vector3d(1, 0, 0) : unit;
        var height = 0d;
        var previous = start;
        for (var i = first; i <= last; i++)
        {
            var points = spans[i].Bezier!.ControlPoints;
            foreach (var point in points[(points[0] == previous ? 1 : 0)..])
                height = Math.Max(height, point.OffsetFrom(start).Cross(axis).Length);
            previous = points[^1];
        }
        return height;
    }

    private static double TurningAngle(Vector3d a, Vector3d b) =>
        a.Length > Line3d.EffectiveZero && b.Length > Line3d.EffectiveZero &&
        a.TryNormalizeDirection(out var u) && b.TryNormalizeDirection(out var v)
            ? Math.Acos(Math.Clamp(u.Dot(v), -1, 1)) : 0;
}
