// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geometric_rows in SolidCore's blend/blend_setback.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;

namespace TedToolkit.Geometry;

internal static partial class SetbackCorner
{
    internal static SetbackEndSection ReadGeometricSection(SetbackEndSection section, int order)
    {
        if (order is not (1 or 2) || (order == 2 && section.Second is null))
            throw new ArgumentOutOfRangeException(nameof(order));
        var position = section.Position;
        var start = position.Evaluate(0);
        var middle = position.Evaluate(.5);
        var end = position.Evaluate(1);
        if (!Circle3d.TryGetCircumcenter(start, middle, end, out var center, out var normal))
            throw new ArgumentException("The round's end section must be a circular arc.", nameof(section));
        var radius = start.OffsetFrom(center).Length;
        var size = 1 + radius;
        CheckCircle(.25);
        CheckCircle(.75);

        var first = start.OffsetFrom(center).Divide(radius);
        var last = end.OffsetFrom(center).Divide(end.OffsetFrom(center).Length);
        var opening = 1 + first.Dot(last);
        if (!(opening > 1e-9))
            throw new ArgumentException("The round's end section must span less than a half-circle.", nameof(section));
        var middleDerivative = section.First.EvaluateHomogeneousJet(.5).Point;
        if (CartesianNumerator(middleDerivative, middle).Dot(normal) < 0)
            normal = normal.Scale(-1);
        var middleControl = center.Along(first.Add(last), radius / opening);
        var middleWeight = Math.Sqrt(opening * .5);

        // V = w H' - w' H in the canonical quadratic chart. The translational row
        // and its linear multiple of V are represented together at degree four.
        double[] weights = [1, middleWeight, 1];
        var weightDerivative = Differentiate(weights);
        var x = new[] { start.X, middleControl.X * middleWeight, end.X };
        var y = new[] { start.Y, middleControl.Y * middleWeight, end.Y };
        var z = new[] { start.Z, middleControl.Z * middleWeight, end.Z };
        var vx = Tangent(x);
        var vy = Tangent(y);
        var vz = Tangent(z);
        double[] beta = [ReadBeta(0, 0), ReadBeta(position.Degree, vx.Length - 1)];
        if (order == 2)
            CheckStraightSweep(section.Second!);

        var degree = vx.Length;
        var px = Elevate(x, degree);
        var py = Elevate(y, degree);
        var pz = Elevate(z, degree);
        var pw = Elevate(weights, degree);
        var dx = Multiply(beta, vx);
        var dy = Multiply(beta, vy);
        var dz = Multiply(beta, vz);
        var canonical = new HomogeneousPoint3d[degree + 1];
        var derivative = new HomogeneousPoint3d[degree + 1];
        for (var i = 0; i <= degree; i++)
        {
            canonical[i] = new(new(px[i], py[i], pz[i]), pw[i]);
            derivative[i] = new(normal.Add(new(dx[i], dy[i], dz[i])), 0);
        }
        var knots = UnitKnots(degree + 1);
        return new(new(degree, canonical, knots), new(degree, derivative, knots),
            order == 2 ? new(degree, new HomogeneousPoint3d[degree + 1], knots) : null);

        void CheckCircle(double parameter)
        {
            var offset = position.Evaluate(parameter).OffsetFrom(center);
            if (!(Math.Abs(offset.Length - radius) <= 1e-9 * size &&
                  Math.Abs(offset.Dot(normal)) <= 1e-9 * size))
                throw new ArgumentException("The round's end section must be a circular arc.", nameof(section));
        }

        double[] Tangent(double[] values)
        {
            var a = Multiply(weights, Differentiate(values));
            var b = Multiply(weightDerivative, values);
            for (var i = 0; i < a.Length; i++)
                a[i] -= b[i];
            return a;
        }

        double ReadBeta(int column, int tangentIndex)
        {
            var d = CartesianNumerator(section.First.ControlPoints[column], column == 0 ? start : end);
            var along = d.Dot(normal);
            if (!(along > 0))
                throw new ArgumentException("A rail turns back across its end section.", nameof(section));
            var tangent = new Vector3d(vx[tangentIndex], vy[tangentIndex], vz[tangentIndex]);
            return d.Dot(tangent) / (tangent.LengthSquared * along);
        }

        void CheckStraightSweep(HomogeneousBSplineCurve second)
        {
            var constant = default(Vector3d);
            for (var i = 0; i <= position.Degree; i++)
            {
                var h0 = position.ControlPoints[i];
                var h1 = section.First.ControlPoints[i];
                var h2 = second.ControlPoints[i];
                var p = h0.Numerator.Divide(h0.Weight).AsPoint();
                var d = CartesianNumerator(h1, p).Divide(h0.Weight);
                var dd = CartesianNumerator(h2, p).Subtract(d.Scale(2 * h1.Weight)).Divide(h0.Weight);
                if (i == 0)
                    constant = d;
                if (!(d.Subtract(constant).Length <= 1e-9 * constant.Length && dd.Length <= 1e-9 * size))
                    throw new ArgumentException("The G2 round must be a straight sweep of its end section.", nameof(section));
            }
            var betaMax = Math.Max(Math.Abs(beta[0]), Math.Abs(beta[1]));
            var tangentMax = 0d;
            for (var i = 0; i < vx.Length; i++)
                tangentMax = Math.Max(tangentMax, new Vector3d(vx[i], vy[i], vz[i]).MaximumMagnitude);
            if (!(betaMax * tangentMax <= 1e-9))
                throw new ArgumentException("The G2 round's rails must be square to its end section.", nameof(section));
        }
    }

    private static double[] Differentiate(ReadOnlySpan<double> coefficients)
    {
        var result = new double[coefficients.Length - 1];
        for (var i = 0; i < result.Length; i++)
            result[i] = result.Length * (coefficients[i + 1] - coefficients[i]);
        return result;
    }

    private static Vector3d CartesianNumerator(HomogeneousPoint3d derivative, Point3d point) =>
        derivative.Numerator.Subtract(point.OffsetFrom(default).Scale(derivative.Weight));
}
