// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBSplineCurve::CalculateBoundingBox and SmCurve::CalculateTightBoundingBox in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal Bounds3d GetEdgeControlBounds(ParameterInterval interval)
    {
        if (IsClamped && _controlPoints.Length == Degree + 1)
        {
            if (HasUniformLinearSamples())
                return new(Evaluate(interval.Min), Evaluate(interval.Max));

            // The native control enclosure subdivides a single quadratic or cubic on its full domain.
            var midpoint = DomainStart + (DomainEnd - DomainStart) / 2;
            if (Degree is 2 or 3 && DomainStart < midpoint && midpoint < DomainEnd)
            {
                var (left, right) = Split(midpoint);
                return Enclose(left.ControlPoints).Union(Enclose(right.ControlPoints));
            }
        }

        if (interval.Min == DomainStart && interval.Max == DomainEnd)
            return Enclose(_controlPoints);
        var lower = SplineBasis.FindSpan(_knots, Degree, interval.Min, SplineKnotSide.Right) - Degree;
        var upper = SplineBasis.FindSpan(_knots, Degree, interval.Max, SplineKnotSide.Left);
        return Enclose(_controlPoints.AsSpan(lower, upper - lower + 1));

        static Bounds3d Enclose(ReadOnlySpan<Point3d> points)
        {
            var bounds = Bounds3d.Empty;
            foreach (var point in points)
                bounds = bounds.Include(point);
            return bounds;
        }
    }

    internal Bounds3d GetEdgeExtremumBounds(ParameterInterval interval, bool includeNativeKnots)
    {
        var bounds = new Bounds3d(Evaluate(interval.Min), Evaluate(interval.Max));
        if (includeNativeKnots)
        {
            // The native tight path adds the final support knot and low-continuity knots before restricting extrema.
            bounds = bounds.Include(Evaluate(DomainEnd));
            for (var i = Degree + 1; i < _controlPoints.Length; i++)
            {
                var parameter = _knots[i];
                if (parameter == _knots[i - 1] || parameter == DomainEnd)
                    continue;
                var continuity = CurveContinuity.Evaluate(this, parameter, Math.PI / 90);
                if (continuity.Parametric < CurveContinuityOrder.First ||
                    continuity.Parametric == CurveContinuityOrder.First && continuity.Geometric <= CurveContinuityOrder.First)
                    bounds = bounds.Include(Evaluate(parameter));
            }
        }
        if (interval.Length == 0)
            return bounds;

        var pieces = RefinePointQuerySpans(interval);
        var unitKnots = new double[2 * (Degree + 1)];
        unitKnots.AsSpan(Degree + 1).Fill(1);
        for (var i = Degree; i < pieces._controlPoints.Length; i++)
        {
            var lower = pieces._knots[i];
            var upper = pieces._knots[i + 1];
            if (lower == upper)
                continue;

            var first = i - Degree;
            var controls = pieces._controlPoints.AsSpan(first, Degree + 1);
            ReadOnlySpan<double> weights = pieces._weights.Length == 0 ? [] : pieces._weights.AsSpan(first, Degree + 1);
            var piece = new BSplineCurve(Degree, controls, unitKnots, weights);
            foreach (var axis in EdgeBoundsAxes)
                foreach (var parameter in CoordinateStationaryParameters(piece, axis))
                    bounds = bounds.Include(piece.Evaluate(parameter));
        }
        return bounds;
    }

    private static readonly Vector3d[] EdgeBoundsAxes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];

    private bool HasUniformLinearSamples()
    {
        var start = Evaluate(DomainStart);
        var chord = Evaluate(DomainEnd).OffsetFrom(start);
        var tolerance = 1e-12 * (1 + start.MaximumMagnitude);
        if (chord.Length < tolerance || !chord.TryNormalizeDirection(out var unit))
            return false;
        if (Degree == 1 && _weights.Length == 0)
            return true;

        var range = new ParameterInterval(DomainStart, DomainEnd);
        var step = chord.Divide(3);
        var previous = start;
        var minimumCosine = Math.Cos(Math.PI / 180);
        for (var i = 1; i <= 3; i++)
        {
            var (point, derivative) = EvaluateWithDerivative(range.Evaluate(i / 3d), SplineKnotSide.Left);
            if (point.OffsetFrom(previous).Subtract(step).Length > tolerance ||
                !derivative.TryNormalizeDirection(out var tangent) || Math.Abs(tangent.Dot(unit)) < minimumCosine)
                return false;
            previous = point;
        }
        return true;
    }
}
