// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateCircArcTol and N_CrvGetConicData, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Exact rational B-spline representations of a circle or circular arc.</summary>
public enum CircularSplineDegree
{
    /// <summary>Quadratic Bézier spans with equal angular sweeps.</summary>
    Quadratic = 2,

    /// <summary>Quartic Bézier spans with angular quarter points at the local quarter parameters.</summary>
    Quartic = 4,

    /// <summary>A single quintic Bézier span.</summary>
    Quintic = 5,
}

public readonly partial record struct CircularArc3d
{
    /// <summary>Converts this arc to a clamped rational B-spline traversing the same angular interval.</summary>
    /// <param name="degree">The degree and parameterization of the rational representation.</param>
    /// <returns>
    /// A spline on the unit interval for the quadratic and quartic representations, or on the corresponding
    /// subinterval of a full-turn quintic for the quintic representation.
    /// </returns>
    /// <remarks>
    /// The spline parameter is dimensionless and varies nonlinearly with angle.
    /// A zero-radius circle or zero angular sweep produces a constant spline on the unit interval.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported.</exception>
    /// <exception cref="ArithmeticException">The control net or parameter interval exceeds double precision.</exception>
    public BSplineCurve ToBSplineCurve(CircularSplineDegree degree = CircularSplineDegree.Quadratic)
    {
        if (degree is not (CircularSplineDegree.Quadratic or CircularSplineDegree.Quartic or CircularSplineDegree.Quintic))
            throw new ArgumentOutOfRangeException(nameof(degree));

        var sweep = EndAngleRadians - StartAngleRadians;
        var polynomialDegree = (int)degree;
        if (Circle.Radius == 0 || sweep == 0)
        {
            Span<Point3d> controls = stackalloc Point3d[polynomialDegree + 1];
            Span<double> knots = stackalloc double[2 * controls.Length];
            Span<double> weights = stackalloc double[controls.Length];
            var (sin, cos) = Math.SinCos(StartAngleRadians);
            controls.Fill(MapControl(cos, sin));
            knots[..controls.Length].Clear();
            knots[controls.Length..].Fill(1);
            weights.Fill(1);
            return new(polynomialDegree, controls, knots, weights);
        }

        return degree == CircularSplineDegree.Quintic ? CreateQuintic(sweep) : CreatePiecewise(sweep, polynomialDegree);
    }

    internal static int QuadraticSpanCount(double sweepRadians) => (sweepRadians * (180 / Math.PI)) switch
    {
        < 91 => 1,
        < 181 => 2,
        < 271 => 3,
        _ => 4,
    };

    private BSplineCurve CreatePiecewise(double sweep, int degree)
    {
        var sweepDegrees = sweep * (180 / Math.PI);
        var spans = degree == 2 ? QuadraticSpanCount(sweep) : sweepDegrees < 121 ? 1 : sweepDegrees < 241 ? 2 : 3;
        var step = sweep / spans;
        var middleWeight = Math.Cos(step / 2);
        var (sinStart, cosStart) = Math.SinCos(StartAngleRadians);
        var angle = Math.Atan2(sinStart, cosStart);

        Span<Point3d> points = stackalloc Point3d[degree * spans + 1];
        Span<double> knots = stackalloc double[points.Length + degree + 1];
        Span<double> weights = stackalloc double[points.Length];
        weights.Fill(1);
        knots[..(degree + 1)].Clear();
        knots[points.Length..].Fill(1);

        // The midpoint's unit radial direction is also the weighted quadratic tangent intersection.
        var from = new Vector2d(cosStart, sinStart);
        points[0] = MapControl(from.X, from.Y);
        var firstEighthSine = Math.Sin(step / 8);
        var quarter = firstEighthSine == 0 ? 0.25 : firstEighthSine / (firstEighthSine + Math.Sin(step * (3.0 / 8)));
        var reparameterization = (10 * quarter - 1) / (2 * (3 - 6 * quarter));
        for (var i = 0; i < spans; i++)
        {
            var first = i * degree;
            var (sinMid, cosMid) = Math.SinCos(angle + (i + 0.5) * step);
            var (sinEnd, cosEnd) = Math.SinCos(angle + (i + 1) * step);
            var mid = new Vector2d(cosMid, sinMid);
            var to = new Vector2d(cosEnd, sinEnd);
            points[first + degree] = MapControl(to.X, to.Y);
            if (degree == 2)
            {
                weights[first + 1] = middleWeight;
                points[first + 1] = MapControl(mid.X / middleWeight, mid.Y / middleWeight);
            }
            else
            {
                WriteQuarticSpan(points.Slice(first, 5), weights.Slice(first, 5), from, mid, to,
                    middleWeight, reparameterization);
            }

            if (i + 1 < spans)
                knots.Slice(first + degree + 1, degree).Fill((i + 1.0) / spans);
            from = to;
        }

        if (sweep == Math.Tau)
            points[^1] = points[0];
        return new(degree, points, knots, weights);
    }

    private void WriteQuarticSpan(Span<Point3d> points, Span<double> weights,
        Vector2d start, Vector2d middle, Vector2d end, double quadraticWeight, double reparameterization)
    {
        // Compose the homogeneous quadratic with its symmetric rational parameter map.
        // Symmetry makes the two outer middle weights equal.
        var outer = reparameterization * (1 + quadraticWeight);
        var endpointFactor = 2.0 / 3 * reparameterization * reparameterization;
        var middleFactor = (1 + 4 * reparameterization * reparameterization) / 3;
        var inner = 2 * endpointFactor + middleFactor * quadraticWeight;
        weights[1] = outer;
        weights[2] = inner;
        weights[3] = outer;
        points[1] = MapControl(reparameterization * (start.X + middle.X) / outer,
            reparameterization * (start.Y + middle.Y) / outer);
        points[2] = MapControl((endpointFactor * (start.X + end.X) + middleFactor * middle.X) / inner,
            (endpointFactor * (start.Y + end.Y) + middleFactor * middle.Y) / inner);
        points[3] = MapControl(reparameterization * (middle.X + end.X) / outer,
            reparameterization * (middle.Y + end.Y) / outer);
    }

    private BSplineCurve CreateQuintic(double sweep)
    {
        var fullTurn = new BSplineCurve(5,
            [new(1, 0, 0), new(1, 4, 0), new(-3, 2, 0), new(-3, -2, 0), new(1, -4, 0), new(1, 0, 0)],
            [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], [5, 1, 1, 1, 1, 5]);
        var local = fullTurn;
        if (sweep < Math.Tau)
        {
            // The first half of the quintic has a strictly increasing angle in [0, π].
            // The other cut follows by symmetry of the full-turn control net.
            var target = (Math.Tau - sweep) / 2;
            var lower = 0.0;
            var upper = 0.5;
            while (Math.BitIncrement(lower) < upper)
            {
                var u = lower + (upper - lower) / 2;
                var point = fullTurn.Evaluate(u);
                if (Math.Atan2(point.Y, point.X) < target)
                    lower = u;
                else
                    upper = u;
            }

            var start = lower + (upper - lower) / 2;
            var end = 1 - start;
            if (!(start < end))
                throw new ArithmeticException("The quintic parameter interval cannot represent this angular sweep.");
            local = fullTurn.Extract(new(start, end));
        }

        var (sinStart, cosStart) = Math.SinCos(StartAngleRadians);
        var (sin, cos) = Math.SinCos(Math.Atan2(sinStart, cosStart) - (Math.Tau - sweep) / 2);
        Span<Point3d> points = stackalloc Point3d[6];
        for (var i = 0; i < points.Length; i++)
        {
            var point = local.ControlPoints[i];
            points[i] = MapControl(point.X * cos - point.Y * sin, point.X * sin + point.Y * cos);
        }
        return new(5, points, local.Knots, local.Weights);
    }

    private Point3d MapControl(double x, double y)
    {
        var point = Circle.Frame.EvaluatePlane(new(Circle.Radius * x, Circle.Radius * y));
        if (!point.IsFinite)
            throw new ArithmeticException("The circular spline controls must be finite.");
        return point;
    }
}
