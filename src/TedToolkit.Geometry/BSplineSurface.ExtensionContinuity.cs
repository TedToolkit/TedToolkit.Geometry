// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the reflected strip corrections in N_SrfExtendByParamDist, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private void CorrectReflectedSurfaceControls(bool alongU, bool atStart, int degree, int count,
        int lineCount, double firstWidth, double nextWidth, bool matchCurvature, Span<SurfaceTaylorControl> strip)
    {
        var width = ScaledNumber.From(firstWidth);
        var next = ScaledNumber.From(nextWidth);
        var degreeFactor = ScaledNumber.From(degree);
        var firstScale = degreeFactor.Divide(width);
        var secondScale = degreeFactor.Multiply(ScaledNumber.From(degree - 1)).Divide(width.Multiply(width.Add(next)));
        var spanRatio = ScaledNumber.From(2).Add(next.Divide(width));
        if (_weights.Length == 0)
        {
            if (matchCurvature)
                for (var line = 0; line < lineCount; line++)
                {
                    var adjacent = ReadWeightedSurfaceExtensionControl(alongU, atStart, line, 1);
                    var second = ReadWeightedSurfaceExtensionControl(alongU, atStart, line, 2);
                    var offset = line * count;
                    strip[offset + 2] = second.Add(strip[offset + 1].Subtract(adjacent).Scale(spanRatio));
                }
            return;
        }

        // One scalar corrects every first exterior row so that the rational
        // quotient has a compatible transverse derivative along the whole edge.
        var maximum = default(ScaledNumber);
        var referenceLine = 0;
        for (var line = 0; line < lineCount; line++)
        {
            var edgeWeight = strip[line * count].Weight;
            var adjacentWeight = strip[line * count + 1].Weight;
            var change = adjacentWeight.Subtract(edgeWeight).Divide(edgeWeight);
            if (line == 0 || change.Subtract(maximum).Significand > 0)
            {
                maximum = change;
                referenceLine = line;
            }
        }
        var twice = ScaledNumber.From(2);
        var tangentCorrection = maximum.Multiply(firstScale).Multiply(twice);
        var firstCoefficient = twice.Add(tangentCorrection.Divide(firstScale));
        var speedCorrection = default(ScaledNumber);
        var weightCorrection = default(ScaledNumber);
        if (matchCurvature)
        {
            var offset = referenceLine * count;
            var boundary = strip[offset];
            var outerFirst = strip[offset + 1];
            var outerSecond = strip[offset + 2];
            var innerFirst = ReadWeightedSurfaceExtensionControl(alongU, atStart, referenceLine, 1);
            var innerSecond = ReadWeightedSurfaceExtensionControl(alongU, atStart, referenceLine, 2);
            var delta = boundary.Subtract(atStart ? innerFirst : outerFirst).Scale(firstScale);
            var curvature = innerFirst.Subtract(outerFirst).Scale(spanRatio).Add(outerSecond.Subtract(innerSecond));
            var orientation = ScaledNumber.From(atStart ? 1 : -1);
            var right = curvature.Scale(secondScale.Multiply(orientation)).Subtract(delta.Scale(tangentCorrection.Multiply(twice)));
            (speedCorrection, weightCorrection) = SolveSurfaceExtensionCurvature(delta, boundary, right);
        }

        var secondCoefficient = firstCoefficient.Multiply(speedCorrection.Add(tangentCorrection.Multiply(twice)));
        for (var line = 0; line < lineCount; line++)
        {
            var offset = line * count;
            var boundary = strip[offset];
            var innerFirst = ReadWeightedSurfaceExtensionControl(alongU, atStart, line, 1);
            var outerFirst = boundary.Scale(firstCoefficient).Subtract(innerFirst);
            strip[offset + 1] = outerFirst;
            if (matchCurvature)
            {
                var innerSecond = ReadWeightedSurfaceExtensionControl(alongU, atStart, line, 2);
                var correctedDelta = boundary.Subtract(atStart ? innerFirst : outerFirst);
                var adjustment = correctedDelta.Scale(secondCoefficient).Add(boundary.Scale(weightCorrection))
                    .Scale(ScaledNumber.From(1).Divide(secondScale));
                strip[offset + 2] = innerSecond.Add(outerFirst.Subtract(innerFirst).Scale(spanRatio)).Add(adjustment);
            }
        }
    }

    private static (ScaledNumber Speed, ScaledNumber Weight) SolveSurfaceExtensionCurvature(
        SurfaceTaylorControl tangent, SurfaceTaylorControl point, SurfaceTaylorControl right)
    {
        ReadOnlySpan<ScaledNumber> values =
        [
            tangent.X, point.X, right.X,
            tangent.Y, point.Y, right.Y,
            tangent.Z, point.Z, right.Z,
            tangent.Weight, point.Weight, right.Weight,
        ];
        var exponent = long.MinValue;
        foreach (var value in values)
            if (!value.IsZero)
                exponent = Math.Max(exponent, value.Exponent);
        if (exponent == long.MinValue)
            throw new ArithmeticException("The reflected curvature system is singular.");
        var matrix = new DenseMatrix(4, 2);
        Span<double> rhs = stackalloc double[4];
        for (var row = 0; row < 4; row++)
        {
            var i = 3 * row;
            matrix[row, 0] = Scale(values[i]);
            matrix[row, 1] = Scale(values[i + 1]);
            rhs[row] = Scale(values[i + 2]);
        }
        var transpose = matrix.Transpose();
        Span<double> solution = stackalloc double[2];
        if (transpose.Multiply(matrix).Solve(transpose.Multiply(rhs), solution) != LinearSolveStatus.Success ||
            !double.IsFinite(solution[0]) || !double.IsFinite(solution[1]))
            throw new ArithmeticException("The reflected curvature system cannot be solved in finite precision.");
        return (ScaledNumber.From(solution[0]), ScaledNumber.From(solution[1]));

        double Scale(ScaledNumber value) => new ScaledNumber(value.Significand, value.Exponent - exponent).ToDouble();
    }
}
