// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::CalculatePartialNetValues and sm_ComputePartialNetConstants in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Measures the control grid supporting the spans of an active UV rectangle.</summary>
    /// <param name="domain">The contained rectangle, or null to use the full active domain.</param>
    /// <returns>The control polygon corners, unpadded bounds, chord heights, and turning angles.</returns>
    /// <remarks>Interior rectangle boundaries use the span on the inside. A zero-width interval uses the right-hand span at an interior knot.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid or outside the active domain.</exception>
    /// <exception cref="ArithmeticException">A basis coordinate or chord height exceeds the finite coordinate range.</exception>
    public SurfaceControlNetStatistics GetControlNetStatistics(Bounds2d? domain = null)
    {
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        var u = ReadControlRange(KnotsU, DegreeU, rectangle.U);
        var v = ReadControlRange(KnotsV, DegreeV, rectangle.V);
        var first = u.Start * ControlPointCountV + v.Start;
        var p00 = _controlPoints[first];
        var p10 = _controlPoints[u.End * ControlPointCountV + v.Start];
        var p01 = _controlPoints[u.Start * ControlPointCountV + v.End];
        var p11 = _controlPoints[u.End * ControlPointCountV + v.End];
        var basis = CreateControlNetBasis(ReadControlNetChords(p00, p10, p01, p11));
        var bounds = new Bounds3d(p00);
        var local = new Bounds3d(ProjectControlPoint(basis, p00));
        for (var i = u.Start; i <= u.End; i++)
        {
            var row = ControlPoints.Slice(i * ControlPointCountV + v.Start, v.Count);
            foreach (var point in row)
            {
                bounds = bounds.Include(point);
                local = local.Include(ProjectControlPoint(basis, point));
            }
        }

        var selected = ControlPoints[first..];
        var uMeasures = MeasurePolygonVariation(selected, v.Count, 1, u.Count, ControlPointCountV);
        var vMeasures = MeasurePolygonVariation(selected, u.Count, ControlPointCountV, v.Count, 1);
        return new((p00, p10, p01, p11), bounds, basis.WithIntervals(local),
            (uMeasures.Height, vMeasures.Height), (uMeasures.Angle, vMeasures.Angle));
    }

    private static (int Start, int End, int Count) ReadControlRange(ReadOnlySpan<double> knots, int degree, ParameterInterval interval)
    {
        var start = SplineBasis.FindSpan(knots, degree, interval.Min);
        var end = interval.Min == interval.Max ? start : SplineBasis.FindSpan(knots, degree, interval.Max, SplineKnotSide.Left);
        return (start - degree, end, end - start + degree + 1);
    }

    private static (double Height, double Angle) MeasurePolygonVariation(
        ReadOnlySpan<Point3d> points, int lineCount, int lineStride, int pointCount, int pointStride,
        ScaledNumber? distinctPointTolerance = null)
    {
        var height = default(ScaledNumber);
        var angle = 0d;
        for (var line = 0; line < lineCount; line++)
        {
            var begin = line * lineStride;
            var polygonHeight = MeasurePolygonChordHeight(points[begin..], pointCount, pointStride);
            if (IsShorter(height, polygonHeight))
                height = polygonHeight;

            var previous = points[begin];
            var direction = default(Vector3d);
            var turn = 0d;
            for (var index = 1; index < pointCount; index++)
            {
                var point = points[begin + index * pointStride];
                var edge = PositionOffset(point, previous);
                var edgeLength = edge.Length;
                var tolerance = distinctPointTolerance ?? ScaledNumber.From(1e-4 * (1 + point.MaximumMagnitude));
                var skipped = edgeLength.IsZero || IsShorter(edgeLength, tolerance);
                // With a fixed tolerance, subsequent steps begin at the last retained point.
                if (!skipped || distinctPointTolerance is null)
                    previous = point;
                if (skipped)
                    continue;

                var nextDirection = edge.Unit(edgeLength);
                if (direction != default)
                    turn += direction.AngleTo(nextDirection);
                direction = nextDirection;
            }
            angle = Math.Max(angle, turn);
        }

        return (ToFiniteMeasure(height), angle);
    }

    private static ScaledNumber MeasurePolygonChordHeight(ReadOnlySpan<Point3d> points, int count, int stride)
    {
        var tolerance = ScaledNumber.From(SurfaceEffectiveZero);
        var first = points[0];
        var end = count - 1;
        var chord = PositionOffset(points[end * stride], first);
        var length = chord.Length;
        while (end > 1 && IsShorter(length, tolerance))
        {
            end--;
            chord = PositionOffset(points[end * stride], first);
            length = chord.Length;
        }
        if (IsShorter(length, tolerance))
            return default;

        var height = default(ScaledNumber);
        for (var index = 1; index < count; index++)
        {
            var distance = PositionOffset(points[index * stride], first).Cross(chord).Length.Divide(length);
            if (IsShorter(height, distance))
                height = distance;
        }
        return height;
    }
}
