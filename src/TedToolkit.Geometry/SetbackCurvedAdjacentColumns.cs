// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constructive G1 column fit in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackCurvedOuterPatch(SetbackAffinePatch Patch, DenseMatrix HeightEqualities, double[] HeightTargets);

internal static class SetbackCurvedAdjacentColumns
{
    internal static SetbackCurvedOuterPatch? Fit(SetbackCurvedBoundary boundary, int index, SetbackCurvedPatchRows rows)
    {
        var net = rows.Interpolated.Base;
        var (u, v) = (net.DegreeU, net.DegreeV);
        var width = v + 1;
        var controls = net.Controls.ToArray();
        var sharedCount = rows.Interpolated.Heights.Length - (u - 3) * (v - 3);
        var equations = new DenseMatrix(8, sharedCount);
        var targets = new double[equations.RowCount];
        var constraint = 0;
        for (var end = 0; end <= 1; end++)
        {
            var side = end == 0 ? boundary.StartSides[index] : boundary.EndSides[index];
            var edge = end == 0 ? rows.StartColumn : rows.EndColumn;
            var j = end == 0 ? 0 : v;
            var neighbor = end == 0 ? 1 : v - 1;
            var adjacent = FitColumn(side, edge, neighbor);
            if (adjacent is null)
                return null;
            AssignColumn(edge, j);
            AssignColumn(adjacent, neighbor);
        }
        return new(new(new(u, v, controls), rows.Interpolated.Heights), equations, targets);

        void AssignColumn(HomogeneousPoint3d[] column, int j)
        {
            for (var i = 0; i < u - 1; i++)
                controls[i * width + j] = column[i];
            for (var i = u - 1; i <= u; i++)
            {
                var control = i * width + j;
                for (var t = 0; t < sharedCount; t++)
                    equations[constraint, t] = rows.Interpolated.Heights[t].Coefficients.Controls[control];
                targets[constraint++] = column[i].Numerator.Subtract(controls[control].Numerator).Dot(boundary.Axis);
            }
        }

        HomogeneousPoint3d[]? FitColumn(SetbackCurvedSide side, HomogeneousPoint3d[] edge, int j)
        {
            var along = side.TangentU.ControlPoints;
            var across = side.TangentV.ControlPoints;
            if (along.Length > u + 1 || across.Length > u + 1)
                return null;
            var gauge = side.Curve.ElevateDegree(u - 3).ControlPoints;
            var basis = new HomogeneousPoint3d[u + 2 - along.Length + u + 2 - across.Length + 4][];
            var variable = 0;
            AddBasis(along);
            AddBasis(across);
            AddBasis(gauge);

            // Keep the full round jet at the first two rows and match projection and weight at the interior end.
            var system = new DenseMatrix(14, basis.Length);
            var right = new double[system.RowCount];
            var row = 0;
            for (var i = 0; i < 2; i++)
                FillRows(system, right, i, count: 4, ref row);
            for (var i = u - 1; i <= u; i++)
                FillRows(system, right, i, count: 3, ref row);
            var affine = SetbackAffineSystem.Solve(system, right, 1e-9 * (1 + right.Max(value => Math.Abs(value))));
            if (affine is null)
                return null;
            var coefficients = affine.Particular;
            var free = affine.FreeDirections.RowCount;
            if (free > 0)
            {
                // A least-squares fit retains the interpolated projection and weights as closely as the tangent constraint permits.
                var observations = (u - 3) * 3;
                var middle = new DenseMatrix(observations, basis.Length);
                var measured = new double[observations];
                row = 0;
                for (var i = 2; i <= u - 2; i++)
                    FillRows(middle, measured, i, count: 3, ref row);
                var model = new DenseMatrix(observations + free, free);
                var residual = new double[model.RowCount];
                for (var i = 0; i < observations; i++)
                {
                    var observation = middle.GetRowSpan(i);
                    residual[i] = measured[i] - Dot(observation, coefficients);
                    for (var f = 0; f < free; f++)
                        model[i, f] = Dot(observation, affine.FreeDirections.GetRowSpan(f));
                }
                for (var f = 0; f < free; f++)
                    model[observations + f, f] = 1e-9;
                var least = SetbackLeastSquares.Solve(model, residual, 1e-14);
                if (least is null)
                    return null;
                coefficients = affine.Evaluate(least);
            }

            var column = (HomogeneousPoint3d[])edge.Clone();
            column[0] = net[0, j];
            column[1] = net[1, j];
            for (var i = 2; i <= u; i++)
            {
                var point = column[i];
                for (var k = 0; k < basis.Length; k++)
                {
                    var term = basis[k][i];
                    point = new(point.Numerator.Add(term.Numerator.Scale(coefficients[k])), point.Weight + term.Weight * coefficients[k]);
                }
                column[i] = point;
            }
            return column;

            void AddBasis(ReadOnlySpan<HomogeneousPoint3d> field)
            {
                var fieldDegree = field.Length - 1;
                var multiplierDegree = u - fieldDegree;
                for (var k = 0; k <= multiplierDegree; k++)
                {
                    var controls = basis[variable++] = new HomogeneousPoint3d[u + 1];
                    for (var i = 0; i < field.Length; i++)
                    {
                        var factor = (double)RoundedBernstein.Binomial(multiplierDegree, k) * RoundedBernstein.Binomial(fieldDegree, i) /
                            RoundedBernstein.Binomial(u, i + k) / v;
                        controls[i + k] = new(field[i].Numerator.Scale(factor), field[i].Weight * factor);
                    }
                }
            }

            void FillRows(DenseMatrix matrix, double[] rhs, int i, int count, ref int at)
            {
                for (var component = 0; component < count; component++)
                {
                    for (var k = 0; k < basis.Length; k++)
                        matrix[at, k] = Project(basis[k][i], count, component);
                    rhs[at++] = Project(net[i, j], count, component) - Project(edge[i], count, component);
                }
            }
        }

        double Project(HomogeneousPoint3d point, int count, int component) => (count, component) switch
        {
            (4, 0) => point.Numerator.X,
            (4, 1) => point.Numerator.Y,
            (4, 2) => point.Numerator.Z,
            (3, 0) => point.Numerator.Dot(boundary.AxisX),
            (3, 1) => point.Numerator.Dot(boundary.AxisY),
            _ => point.Weight,
        };

        static double Dot(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
        {
            var dot = 0d;
            for (var i = 0; i < left.Length; i++)
                dot += left[i] * right[i];
            return dot;
        }
    }
}
