// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the zero-edge factor and shared-branch ownership rules in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public sealed partial class SplineImplicitField
{
    private sealed partial class FieldTrace
    {
        private bool TryDivideZeroEdges(Cell cell)
        {
            const int maximumOrder = 4;
            var field = cell.Field;
            var source = field.Polynomial;
            var du = source.DegreeU;
            var dv = source.DegreeV;
            var originalClear = field._coefficientScale * RoundingThreshold;
            var productRoundoff = 16 * (Math.BitIncrement(1d) - 1) * (du + dv) * source.MaximumAbsoluteCoefficient;
            var zero = Math.Max(Math.Max(originalClear, productRoundoff), 2 * equation.Residual * field._coefficientScale);
            var rounding = originalClear;
            Span<int> orders = stackalloc int[4];
            for (var edge = 0; edge < orders.Length; edge++)
            {
                var degree = edge < 2 ? du : dv;
                var order = 0;
                var row = RowMaximum(source, edge, 0);
                while (order < degree && row <= zero)
                {
                    rounding = Math.Max(rounding, row);
                    row = RowMaximum(source, edge, ++order);
                }
                if (order > 0 && (order > maximumOrder || order == degree || !(row > 4 * zero)))
                    return false;
                orders[edge] = order;
            }
            if (orders[0] + orders[1] + orders[2] + orders[3] == 0 ||
                orders[0] + orders[1] >= Math.Max(1, du) || orders[2] + orders[3] >= Math.Max(1, dv))
                return false;

            var quotient = source;
            for (var edge = 0; edge < orders.Length; edge++)
                for (var order = 0; order < orders[edge]; order++)
                    quotient = quotient.DivideBoundaryFactor(FixedAxis(edge), edge % 2 == 0);
            if (!(quotient.MaximumAbsoluteCoefficient > 64 * rounding))
                return false;

            var sections = new List<SplineImplicitSection>();
            var meets = new List<Point2d>();
            for (var edge = 0; edge < orders.Length; edge++)
            {
                if (orders[edge] == 0)
                    continue;
                var fixedAxis = FixedAxis(edge);
                var at = edge % 2;
                var row = quotient.GetIsoparametricCoefficients(fixedAxis, at);
                double[] roots = [];
                if (!IsZeroRow(row, rounding) && !Bezier.TryFindBernsteinRoots(row, rounding, out roots))
                    return false;
                foreach (var root in roots)
                    meets.Add(Map(field.Domain, edge < 2 ? new(at, root) : new(root, at)));
                if (edge == 1 && field._continuesAfterU || edge == 3 && field._continuesAfterV)
                    continue;

                var axis = edge < 2 ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
                var previous = 0d;
                foreach (var end in roots.Append(1))
                {
                    if (end - previous <= 1e-12)
                        continue;
                    sections.Add(new(source, null, field.Domain, axis, new(previous, end), at, isTangent: orders[edge] > 1));
                    previous = end;
                }
            }

            for (var row = 0; row < 2; row++)
            for (var column = 0; column < 2; column++)
                if (orders[row] > 0 && orders[2 + column] > 0)
                    meets.Add(Map(field.Domain, new(row, column)));
            foreach (var joint in meets)
                AddJunction(joint, []);
            _sections.AddRange(sections);
            var divided = new SplineImplicitField(quotient, field.Domain, field._hasScale,
                field._continuesAfterU, field._continuesAfterV, rounding / RoundingThreshold);
            _work.Push(cell with { Field = divided, Divided = true });
            return true;
        }

        private static double RowMaximum(BernsteinSurfacePolynomial field, int edge, int row)
        {
            var u = edge < 2;
            var width = field.DegreeV + 1;
            var degree = u ? field.DegreeU : field.DegreeV;
            var index = edge % 2 == 0 ? row : degree - row;
            var count = u ? width : field.DegreeU + 1;
            var first = u ? index * width : index;
            var stride = u ? 1 : width;
            var coefficients = field.Coefficients;
            var maximum = 0d;
            for (var i = 0; i < count; i++)
                maximum = Math.Max(maximum, Math.Abs(coefficients[first + i * stride]));
            return maximum;
        }

        private static SurfaceParameterAxis FixedAxis(int edge) =>
            edge < 2 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
    }
}
