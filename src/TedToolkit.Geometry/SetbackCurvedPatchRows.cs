// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the fixed rows and free-height layout in SolidCore's blend/blend_setback/curved.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;
using static TedToolkit.Geometry.SetbackPolynomialBasis;

namespace TedToolkit.Geometry;

internal sealed record SetbackCurvedPatchRows(SetbackAffinePatch Interpolated,
    HomogeneousPoint3d[] StartColumn, HomogeneousPoint3d[] EndColumn, int NextFreeVariable)
{
    internal static SetbackCurvedPatchRows Create(SetbackCurvedBoundary boundary, int index, int degree, int firstFreeVariable)
    {
        if (degree is < 3 or > 9)
            throw new ArgumentOutOfRangeException(nameof(degree));
        var terms = ReadMonomials(degree);
        if (firstFreeVariable < terms.Length)
            throw new ArgumentOutOfRangeException(nameof(firstFreeVariable));
        var start = boundary.StartSides[index];
        var end = boundary.EndSides[index];
        var next = (index + 1) % boundary.Rounds.Length;
        var u = Math.Max(start.Curve.Degree, end.Curve.Degree) + 3;
        var (position, jet) = boundary.GetRoundRibbon(index);
        var v = Math.Max(Math.Max(jet.Degree, degree), 5);
        var width = v + 1;
        var net = new HomogeneousPoint3d[(u + 1) * width];
        var fixedPosition = position.ElevateDegree(v).ControlPoints;
        var fixedJet = jet.ElevateDegree(v).ControlPoints;
        var first = boundary.BasePoints[index];
        var last = boundary.BasePoints[next];
        var firstTangent = start.InteriorDirection;
        var lastTangent = end.InteriorDirection;
        for (var j = 0; j < width; j++)
        {
            net[j] = fixedPosition[j];
            net[width + j] = Add(fixedPosition[j], fixedJet[j], 1d / u);
            var t = (double)j / v;
            var xy = Lift(double.Lerp(first.X, last.X, t), double.Lerp(first.Y, last.Y, t));
            var slope = Lift(double.Lerp(firstTangent.X, lastTangent.X, t), double.Lerp(firstTangent.Y, lastTangent.Y, t));
            net[u * width + j] = new(xy, 1);
            net[(u - 1) * width + j] = new(xy.Add(slope.Divide(u)), 1);
            var cubic = SetbackFacePlane.Bezier([net[j], Add(net[j], fixedJet[j], 1d / 3),
                new(xy.Add(slope.Divide(3)), 1), net[u * width + j]]);
            var elevated = cubic.ElevateDegree(u).ControlPoints;
            for (var i = 2; i <= u - 2; i++)
                net[i * width + j] = elevated[i];
        }

        var count = (u - 3) * (v - 3);
        var heights = new SetbackHeightBasis[terms.Length + count];
        var a = boundary.Domain[index];
        var b = boundary.Domain[next];
        double[] x = [a.X, b.X], y = [a.Y, b.Y];
        double[] dx = [firstTangent.X / boundary.Radius, lastTangent.X / boundary.Radius];
        double[] dy = [firstTangent.Y / boundary.Radius, lastTangent.Y / boundary.Radius];
        for (var t = 0; t < terms.Length; t++)
        {
            var (px, py) = terms[t];
            var edge = Elevate(AlongLine(px, py, x, y, degree), v);
            var slope = new double[v + 1];
            if (px > 0)
                Accumulate(px, px - 1, py, dx);
            if (py > 0)
                Accumulate(py, px, py - 1, dy);
            var coefficients = new double[net.Length];
            edge.CopyTo(coefficients, u * width);
            for (var j = 0; j < width; j++)
                coefficients[(u - 1) * width + j] = edge[j] + slope[j] / u;
            heights[t] = new(t, new(u, v, coefficients));

            void Accumulate(int power, int xPower, int yPower, double[] direction)
            {
                var component = Elevate(Multiply(AlongLine(xPower, yPower, x, y, degree - 1), direction), v);
                for (var j = 0; j < width; j++)
                    slope[j] += power * component[j];
            }
        }
        var variable = firstFreeVariable;
        for (var i = 2; i <= u - 2; i++)
        for (var j = 2; j <= v - 2; j++)
        {
            var coefficients = new double[net.Length];
            coefficients[i * width + j] = 1;
            heights[terms.Length + variable - firstFreeVariable] = new(variable, new(u, v, coefficients));
            variable++;
        }
        return new(new(new(u, v, net), heights), ReadColumn(start, 0), ReadColumn(end, v), variable);

        Vector3d Lift(double sx, double sy) => boundary.AxisX.Scale(sx).Add(boundary.AxisY.Scale(sy));

        HomogeneousPoint3d[] ReadColumn(SetbackCurvedSide side, int j)
        {
            var column = side.Curve.ElevateDegree(u).ControlPoints.ToArray();
            column[0] = net[j];
            column[1] = net[width + j];
            return column;
        }

        static HomogeneousPoint3d Add(HomogeneousPoint3d a, HomogeneousPoint3d b, double scale) =>
            new(a.Numerator.Add(b.Numerator.Scale(scale)), a.Weight + b.Weight * scale);
    }
}
