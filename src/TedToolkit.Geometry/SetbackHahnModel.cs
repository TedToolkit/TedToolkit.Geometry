// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar G2 patch basis in SolidCore's blend/blend_setback.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;
using static TedToolkit.Geometry.SetbackPolynomialBasis;

namespace TedToolkit.Geometry;

internal sealed class SetbackHahnModel
{
    private const int DegreeU = SetbackHahnBoundary.PatchDegree;
    private readonly HomogeneousPoint3d[][] _retained;
    private readonly double[][][] _boundaryBasis;
    private readonly BernsteinTensor[][] _interiorBasis;
    private readonly int _degree;
    private readonly int _termCount;

    internal SetbackHahnModel(SetbackHahnBoundary boundary, int degree)
    {
        _degree = degree;
        var terms = ReadMonomials(degree);
        _termCount = terms.Length;
        var count = boundary.Domain.Length;
        _retained = new HomogeneousPoint3d[count][];
        _boundaryBasis = new double[count][][];
        _interiorBasis = new BernsteinTensor[count][];
        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var left = boundary.Domain[i];
            var right = boundary.Domain[next];
            var width = Math.Max(degree + 1, boundary.RoundRows[i][0].Length);
            var saved = new HomogeneousPoint3d[3 * width];
            for (var row = 0; row < 3; row++)
                ElevateRow(boundary.RoundRows[i][row], saved.AsSpan(row * width, width));
            _retained[i] = saved;
            _boundaryBasis[i] = CreateEdgeBasis(terms, left, right, boundary.Tangents[i], boundary.Tangents[next], degree, width - 1);

            var previous = boundary.Domain[(i + count - 1) % count];
            var x = new BernsteinTensor(1, 1, [0, .5 * (left.X + previous.X), .5 * (left.X + right.X), left.X]);
            var y = new BernsteinTensor(1, 1, [0, .5 * (left.Y + previous.Y), .5 * (left.Y + right.Y), left.Y]);
            _interiorBasis[i] = Array.ConvertAll(terms, term => OverPatch(term.X, term.Y, x, y, degree));
        }
    }

    internal int VariableCount => 3 * _termCount;

    internal SetbackBezierNet[] Evaluate(ReadOnlySpan<double> variables)
    {
        var count = _retained.Length;
        var nets = new SetbackBezierNet[2 * count];
        for (var i = 0; i < count; i++)
        {
            var width = _retained[i].Length / 3;
            var round = new HomogeneousPoint3d[(DegreeU + 1) * width];
            _retained[i].CopyTo(round, 0);
            var inner = new HomogeneousPoint3d[(_degree + 1) * (_degree + 1)];
            for (var j = 0; j < _termCount; j++)
            {
                var vector = new Vector3d(variables[j], variables[_termCount + j], variables[2 * _termCount + j]);
                if (vector == default)
                    continue;
                var edge = _boundaryBasis[i][j];
                var patch = _interiorBasis[i][j].Controls;
                for (var k = 0; k < edge.Length; k++)
                    round[3 * width + k] = Add(round[3 * width + k], vector, edge[k]);
                for (var k = 0; k < patch.Length; k++)
                    inner[k] = Add(inner[k], vector, patch[k]);
            }
            for (var j = 3 * width; j < round.Length; j++)
                round[j] = round[j] with { Weight = 1 };
            for (var j = 0; j < inner.Length; j++)
                inner[j] = inner[j] with { Weight = 1 };
            nets[i] = new(DegreeU, width - 1, round);
            nets[count + i] = new(_degree, _degree, inner);
        }
        return nets;
    }

    private static double[][] CreateEdgeBasis((int X, int Y)[] terms, Point2d a, Point2d b,
        Vector2d da, Vector2d db, int degree, int across)
    {
        double[] x = [a.X, b.X], y = [a.Y, b.Y];
        double[] dx = [da.X, -db.X], dy = [da.Y, -db.Y];
        var dxx = Multiply(dx, dx);
        var dxy = Multiply(dx, dy);
        var dyy = Multiply(dy, dy);
        var width = across + 1;
        var result = new double[terms.Length][];
        for (var t = 0; t < terms.Length; t++)
        {
            var (px, py) = terms[t];
            var f = Elevate(AlongLine(px, py, x, y, degree), across);
            var df = new double[width];
            var ddf = new double[width];
            AddSlope(px, px - 1, py, dx, 1, df);
            AddSlope(py, px, py - 1, dy, 1, df);
            AddSlope(px * (px - 1), px - 2, py, dxx, 2, ddf);
            AddSlope(2 * px * py, px - 1, py - 1, dxy, 2, ddf);
            AddSlope(py * (py - 1), px, py - 2, dyy, 2, ddf);

            var rows = new double[3 * width];
            for (var j = 0; j < width; j++)
            {
                rows[j + 2 * width] = f[j];
                rows[j + width] = f[j] + df[j] / DegreeU;
                rows[j] = 2 * rows[j + width] - f[j] + ddf[j] / (DegreeU * (DegreeU - 1));
            }
            result[t] = rows;
        }
        return result;

        void AddSlope(int factor, int px, int py, double[] directions, int order, double[] target)
        {
            if (factor == 0)
                return;
            var coefficient = Elevate(Multiply(AlongLine(px, py, x, y, degree - order), directions), across);
            for (var j = 0; j < target.Length; j++)
                target[j] += factor * coefficient[j];
        }
    }

    private static void ElevateRow(ReadOnlySpan<HomogeneousPoint3d> row, Span<HomogeneousPoint3d> target)
    {
        var controls = row.ToArray();
        var x = Elevate(Array.ConvertAll(controls, h => h.Numerator.X), target.Length - 1);
        var y = Elevate(Array.ConvertAll(controls, h => h.Numerator.Y), target.Length - 1);
        var z = Elevate(Array.ConvertAll(controls, h => h.Numerator.Z), target.Length - 1);
        var weights = Elevate(Array.ConvertAll(controls, h => h.Weight), target.Length - 1);
        for (var i = 0; i < target.Length; i++)
            target[i] = new(new(x[i], y[i], z[i]), weights[i]);
    }

    private static HomogeneousPoint3d Add(HomogeneousPoint3d point, Vector3d term, double factor) =>
        new(point.Numerator.Add(term.Scale(factor)), point.Weight);
}
