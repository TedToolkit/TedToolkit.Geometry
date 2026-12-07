// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular replacement in sm_FlushCrv, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class CurveApproximation
{
    private static bool TryRecognizeCircle(ICurve3d source, ParameterInterval domain, List<CubicSpan> spans,
        double tolerance, bool matchParameters, [NotNullWhen(true)] out BSplineCurve? result, out double maximumDeviation)
    {
        result = null;
        maximumDeviation = 0;
        if (spans.Count < 2)
            return false;
        if (source is SurfaceLiftTrace)
            return TryRecognizeLiftCircle(spans, domain, tolerance, out result);
        var first = spans[0];
        if (!CircularArc3d.TryFitFromTangents(first.Start.Point, first.Start.Derivative, first.End.Point, first.End.Derivative, 1e-8, out var head))
            return false;

        var circle = head.Circle;
        var position = first.Start.Point;
        var previous = circle.Frame.XAxis;
        var radialTolerance = 1e-8 * (1 + first.Start.Point.MaximumMagnitude + first.End.Point.MaximumMagnitude);
        var size = first.End.Point.OffsetFrom(first.Start.Point).Length + spans[^1].End.Point.OffsetFrom(first.End.Point).Length;
        if (circle.Radius > 100 * size)
            return false;

        var sweep = 0d;
        foreach (var span in spans)
        {
            var radial = span.End.Point.OffsetFrom(circle.Center);
            if (span.Start.Point != position || !radial.TryNormalizeDirection(out var next) ||
                Math.Abs(radial.Length - circle.Radius) > radialTolerance ||
                Math.Abs(radial.Dot(circle.Frame.ZAxis)) > radialTolerance)
                return false;
            var turn = Math.Atan2(circle.Frame.ZAxis.Dot(previous.Cross(next)), previous.Dot(next));
            if (!(turn > 0))
                return false;
            sweep += turn;
            position = span.End.Point;
            previous = next;
        }
        if (sweep > Math.Tau + 1e-12)
            return false;

        BSplineCurve candidate;
        try
        {
            candidate = new CircularArc3d(circle, 0, Math.Min(sweep, Math.Tau)).ToBSplineCurve().Reparameterize(domain);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        // Preserve the sampled correspondence of the span boundaries before replacing the cubic.
        maximumDeviation = candidate.Evaluate(first.Start.Parameter).OffsetFrom(first.Start.Point).Length;
        if (!double.IsFinite(maximumDeviation) || maximumDeviation > tolerance)
            return false;
        foreach (var span in spans)
        {
            var boundary = candidate.Evaluate(span.End.Parameter).OffsetFrom(span.End.Point).Length;
            if (!double.IsFinite(boundary) || boundary > tolerance)
                return false;
            maximumDeviation = Math.Max(maximumDeviation, boundary);
            for (var sample = 1; sample <= 3; sample++)
            {
                var fraction = sample / 4d;
                var parameter = span.Start.Parameter + fraction * (span.End.Parameter - span.Start.Parameter);
                var point = source.Evaluate(parameter, parameter == span.End.Parameter ? SplineKnotSide.Left : SplineKnotSide.Right);
                var distance = candidate.Evaluate(parameter).OffsetFrom(point).Length;
                if (!matchParameters && distance > 0)
                    distance = Math.Min(distance, candidate.DropPoint(point, new(InitialParameter: parameter)).Solution?.Distance ?? distance);
                if (!double.IsFinite(distance) || distance > tolerance)
                    return false;
                maximumDeviation = Math.Max(maximumDeviation, distance);
            }
        }
        result = candidate;
        return true;
    }

    private static bool TryRecognizeLiftCircle(List<CubicSpan> spans, ParameterInterval domain, double tolerance,
        [NotNullWhen(true)] out BSplineCurve? result)
    {
        result = null;
        var first = spans[0];
        var start = first.Start.Point;
        var end = first.End.Point;
        var tangentStart = first.FirstHandle.OffsetFrom(start);
        var tangentEnd = end.OffsetFrom(first.SecondHandle);
        if (!tangentStart.Cross(tangentEnd).TryUnitize(out var normal))
            return false;
        var radialStart = new Line3d(start, normal.Cross(tangentStart));
        var radialEnd = new Line3d(end, normal.Cross(tangentEnd));
        if (!radialStart.TryGetClosestParameters(radialEnd, out var closest))
            return false;

        var center = radialStart.Evaluate(closest.FirstParameter);
        var previous = start.OffsetFrom(center);
        var radius = previous.Length;
        var size = start.OffsetFrom(end).Length + end.OffsetFrom(spans[^1].End.Point).Length;
        var radialTolerance = 1e-8 * (1 + start.MaximumMagnitude + end.MaximumMagnitude);
        if (!(radius > 0 && double.IsFinite(radius) && radius <= 100 * size))
            return false;
        if (!Frame3d.TryCreate(center, previous, previous.Cross(end.OffsetFrom(center)).Cross(previous), out var frame))
            return false;

        var sweep = 0d;
        foreach (var span in spans)
        {
            var radial = span.End.Point.OffsetFrom(center);
            if (Math.Abs(radial.Length - radius) > radialTolerance ||
                !previous.TryNormalizeDirection(out var firstDirection) ||
                !radial.TryNormalizeDirection(out var lastDirection))
                return false;
            sweep += Math.Atan2(firstDirection.Cross(lastDirection).Length, firstDirection.Dot(lastDirection));
            previous = radial;
        }
        if (!(sweep > 0 && double.IsFinite(sweep)))
            return false;
        var circle = new Circle3d(frame, radius);
        var fit = new CircularArc3d(circle, 0, Math.Min(sweep, Math.Tau)).ToBSplineCurve().Reparameterize(domain);
        // The lifted-curve builder retains the Hermite deviation and verifies the arc at its cuts.
        if (fit.Evaluate(domain.Min).OffsetFrom(start).Length > tolerance)
            return false;
        foreach (var span in spans)
            if (fit.Evaluate(span.End.Parameter).OffsetFrom(span.End.Point).Length > tolerance)
                return false;
        result = fit;
        return true;
    }
}
