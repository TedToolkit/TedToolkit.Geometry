// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Local::natural and Local::ruled in surface/extend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private (BSplineSurface? Surface, double Error, bool WeightLimited) BuildCertifiedContinuation(bool alongU,
        bool atStart, double target, double boundary, double firstInside, CertifiedSurfaceContinuation mode)
    {
        var axisKnots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var alongCount = alongU ? ControlPointCountU : ControlPointCountV;
        var rowCount = alongU ? ControlPointCountV : ControlPointCountU;
        if (mode is CertifiedSurfaceContinuation.Tangent or CertifiedSurfaceContinuation.Curvature)
            return BuildCertifiedMirror(alongU, atStart, target, mode == CertifiedSurfaceContinuation.Curvature);

        var rational = _weights.Length != 0;
        var knots = new double[checked(axisKnots.Length + degree)];
        axisKnots.AsSpan(atStart ? 1 : 0, axisKnots.Length - 1).CopyTo(knots.AsSpan(atStart ? degree + 1 : 0));
        knots.AsSpan(atStart ? 0 : axisKnots.Length - 1, degree + 1).Fill(target);
        if (!KeepsDistinctKnots(knots, RequiredKnotGap(knots[0], knots[^1])))
            return default;

        var ratio = mode == CertifiedSurfaceContinuation.Ruled && rational
            ? LargestEndWeightRatio(alongU, atStart, rowCount)
            : (Interval)1;
        var step = ReadContinuationStep(atStart, target, boundary, firstInside);
        return StoreCertifiedContinuation(alongU, atStart, knots, degree, (row, origin, jointWeight) =>
            mode == CertifiedSurfaceContinuation.Natural
                ? ContinueNaturalRow(alongU, atStart, row, alongCount, degree, axisKnots, firstInside, boundary, origin, step)
                : ContinueRuledRow(alongU, atStart, row, degree, origin, jointWeight, ratio, step));
    }

    internal double GetNaturalContinuationWeightFloor(bool alongU, bool atStart, double target)
    {
        if (_weights.Length == 0)
            return 1;
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var alongCount = alongU ? ControlPointCountU : ControlPointCountV;
        var rowCount = alongU ? ControlPointCountV : ControlPointCountU;
        var boundary = atStart ? knots[0] : knots[^1];
        var firstInside = atStart ? knots[degree + 1] : knots[^(degree + 2)];
        var step = ReadContinuationStep(atStart, target, boundary, firstInside);
        var minimum = double.PositiveInfinity;
        foreach (var weight in _weights)
            minimum = Math.Min(minimum, weight);
        for (var row = 0; row < rowCount; row++)
        {
            var (origin, _) = ReadStoredSurfaceControl(alongU, atStart, row, 0);
            foreach (var control in ContinueNaturalRow(alongU, atStart, row, alongCount, degree, knots, firstInside,
                         boundary, origin, step))
                minimum = Math.Min(minimum, control.Weight.Low);
        }
        return minimum;
    }

    private static Interval ReadContinuationStep(bool atStart, double target, double boundary, double firstInside)
    {
        var outside = atStart ? ((Interval)boundary).TightSubtract(target) : ((Interval)target).TightSubtract(boundary);
        var span = atStart ? ((Interval)firstInside).TightSubtract(boundary) : ((Interval)boundary).TightSubtract(firstInside);
        return outside.TightDivide(span);
    }

    private (BSplineSurface? Surface, double Error, bool WeightLimited) StoreCertifiedContinuation(bool alongU,
        bool atStart, double[] knots, int added, Func<int, Point3d, double, RoundedSplineControl[]> makeControls)
    {
        var alongCount = alongU ? ControlPointCountU : ControlPointCountV;
        var rowCount = alongU ? ControlPointCountV : ControlPointCountU;
        var rational = _weights.Length != 0;
        var newCountV = alongU ? ControlPointCountV : ControlPointCountV + added;
        var points = new Point3d[SurfaceExtensionGridSize(rowCount, alongCount + added)];
        var weights = rational ? new double[points.Length] : [];
        var interior = atStart ? added : 0;
        for (var row = 0; row < rowCount; row++)
        for (var coordinate = 0; coordinate < alongCount; coordinate++)
        {
            var from = alongU ? coordinate * _countV + row : row * _countV + coordinate;
            var to = Index(row, coordinate + interior);
            points[to] = _controlPoints[from];
            if (rational)
                weights[to] = _weights[from];
        }

        var reference = ReadStoredSurfaceControl(alongU, atStart, 0, 0).Point;
        var size = 0d;
        var positionError = 0d;
        var weightError = 0d;
        var minimumWeight = double.PositiveInfinity;
        for (var row = 0; row < rowCount; row++)
        {
            var (origin, jointWeight) = ReadStoredSurfaceControl(alongU, atStart, row, 0);
            var originOffset = Difference(origin, reference);
            size = Math.Max(size, ReadNorm(originOffset).High);
            minimumWeight = Math.Min(minimumWeight, jointWeight);
            var controls = makeControls(row, origin, jointWeight);
            for (var i = 0; i < controls.Length; i++)
            {
                var control = controls[i];
                var idealWeight = rational ? control.Weight : (Interval)1;
                if (!idealWeight.IsFinite)
                    return default;
                if (!(idealWeight.Low > 0))
                    return (null, 0, true);
                var weight = Midpoint(idealWeight);
                var local = new RoundedVector3d(control.X.TightDivide(idealWeight),
                    control.Y.TightDivide(idealWeight), control.Z.TightDivide(idealWeight));
                var point = new Point3d(Midpoint(local.X.TightAdd(origin.X)),
                    Midpoint(local.Y.TightAdd(origin.Y)), Midpoint(local.Z.TightAdd(origin.Z)));
                if (!point.IsFinite)
                    return default;
                var coordinate = atStart ? added - 1 - i : alongCount + i;
                var index = Index(row, coordinate);
                points[index] = point;
                if (rational)
                    weights[index] = weight;
                minimumWeight = Math.Min(minimumWeight, weight);
                weightError = Math.Max(weightError, ((Interval)weight).TightSubtract(idealWeight).Magnitude);
                positionError = Math.Max(positionError, ReadNorm(Difference(point, origin) - local).High);
                size = Math.Max(size, ReadNorm(local + originOffset).High);
            }
        }

        // Reweighting moves an ideal control point relative to the ideal surface by at most
        // the hull diameter. The stored positive weights also bound the rational denominator.
        var bound = ((Interval)positionError + (Interval)2 * size * weightError / minimumWeight).High;
        if (!double.IsFinite(bound))
            return default;
        var surface = CreateUnclamped(DegreeU, DegreeV, points, alongU ? knots : _knotsU, alongU ? _knotsV : knots, weights);
        return (surface, bound, false);

        int Index(int row, int coordinate) => alongU ? coordinate * newCountV + row : row * newCountV + coordinate;
    }

    private RoundedSplineControl[] ContinueNaturalRow(bool alongU, bool atStart, int row, int alongCount,
        int degree, double[] knots, double firstInside, double boundary, Point3d origin, Interval step)
    {
        var first = atStart ? 0 : alongCount - degree - 1;
        var span = new RoundedSplineControl[degree + 1];
        for (var i = 0; i < span.Length; i++)
        {
            var depth = atStart ? first + i : alongCount - 1 - (first + i);
            var (point, weight) = ReadStoredSurfaceControl(alongU, atStart, row, depth);
            span[i] = Control(Difference(point, origin) * weight, weight);
        }
        span = ExtractAxis(span, degree + 1, 1, first, knots, Math.Min(boundary, firstInside),
            Math.Max(boundary, firstInside), alongU: true);
        if (atStart)
            Array.Reverse(span);
        var output = new RoundedSplineControl[degree];
        var fraction = step.TightAdd(1);
        var complement = default(Interval).TightSubtract(step);
        for (var level = 0; level < degree; level++)
        {
            var last = degree - 1 - level;
            for (var i = 0; i <= last; i++)
                span[i] = RoundedSplineControl.Add(RoundedSplineControl.Scale(span[i], complement),
                    RoundedSplineControl.Scale(span[i + 1], fraction));
            output[level] = span[last];
        }
        return output;
    }

    private RoundedSplineControl[] ContinueRuledRow(bool alongU, bool atStart, int row, int degree,
        Point3d origin, double jointWeight, Interval largestRatio, Interval step)
    {
        var (previous, previousWeight) = ReadStoredSurfaceControl(alongU, atStart, row, 1);
        var leg = Difference(origin, previous) * previousWeight;
        var increase = (largestRatio.TightMultiply(jointWeight)).TightSubtract(previousWeight);
        increase = new(Math.Max(0, increase.Low), Math.Max(0, increase.High));
        var output = new RoundedSplineControl[degree];
        for (var i = 0; i < degree; i++)
        {
            var factor = step.TightMultiply(i + 1);
            output[i] = Control(leg * factor, ((Interval)jointWeight).TightAdd(factor.TightMultiply(increase)));
        }
        return output;
    }

    private Interval LargestEndWeightRatio(bool alongU, bool atStart, int rowCount)
    {
        var lo = 0d;
        var hi = 0d;
        for (var row = 0; row < rowCount; row++)
        {
            var last = ReadStoredSurfaceControl(alongU, atStart, row, 0).Weight;
            var previous = ReadStoredSurfaceControl(alongU, atStart, row, 1).Weight;
            var ratio = ((Interval)previous).TightDivide(last);
            lo = Math.Max(lo, ratio.Low);
            hi = Math.Max(hi, ratio.High);
        }
        return new(lo, hi);
    }

    private (Point3d Point, double Weight) ReadStoredSurfaceControl(bool alongU, bool atStart, int row, int depth)
    {
        var count = alongU ? ControlPointCountU : ControlPointCountV;
        var coordinate = atStart ? depth : count - 1 - depth;
        var index = alongU ? coordinate * _countV + row : row * _countV + coordinate;
        return (_controlPoints[index], _weights.Length == 0 ? 1 : _weights[index]);
    }

    private static RoundedVector3d Difference(Point3d a, Point3d b) => new(((Interval)a.X).TightSubtract(b.X),
        ((Interval)a.Y).TightSubtract(b.Y), ((Interval)a.Z).TightSubtract(b.Z));

    private static RoundedSplineControl Control(RoundedVector3d numerator, Interval weight) =>
        new(numerator.X, numerator.Y, numerator.Z, weight);
}
