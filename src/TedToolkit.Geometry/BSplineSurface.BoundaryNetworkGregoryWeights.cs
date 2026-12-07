// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the squared-distance Gregory weights in solidcore/src/nurbs/network.rs::Weighted.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed record GregoryCorrection(CrossedAxisFit AlongU, CrossedAxisFit AlongV, BSplineSurface CornerPatch);

    private static void ReadGregoryCorrection(GregoryCorrection source, double u, double v, int orderU, int orderV,
        Span<Vector3d> result)
    {
        Span<double> a = stackalloc double[2];
        Span<double> b = stackalloc double[2];
        ReadGregoryDistance(u, source.AlongV.Start is not null, source.AlongV.End is not null, a);
        ReadGregoryDistance(v, source.AlongU.Start is not null, source.AlongU.End is not null, b);
        var denominator = a[0] + b[0];
        if (denominator == 0)
        {
            result[0] = source.CornerPatch.EvaluateDerivatives(u, v, orderU, orderV, result[1..]).OffsetFrom(default);
            return;
        }

        Span<Vector3d> fromU = stackalloc Vector3d[result.Length];
        Span<Vector3d> fromV = stackalloc Vector3d[result.Length];
        fromU[0] = source.AlongU.Patch.EvaluateDerivatives(u, v, orderU, orderV, fromU[1..]).OffsetFrom(default);
        fromV[0] = source.AlongV.Patch.EvaluateDerivatives(u, v, orderU, orderV, fromV[1..]).OffsetFrom(default);
        var width = orderV + 1;
        // Divide the weighted numerator by A²+B² using the first and mixed partials. The common
        // tensor supplies the corner derivatives where the two weights have no unique limit.
        for (var i = 0; i <= orderU; i++)
            for (var j = 0; j <= orderV; j++)
            {
                var index = i * width + j;
                var numerator = fromU[index].Scale(a[0]).Add(fromV[index].Scale(b[0]));
                if (i != 0)
                {
                    var previous = index - width;
                    numerator = numerator.Add(fromU[previous].Subtract(result[previous]).Scale(a[1]));
                }
                if (j != 0)
                {
                    var previous = index - 1;
                    numerator = numerator.Add(fromV[previous].Subtract(result[previous]).Scale(b[1]));
                }
                result[index] = numerator.Divide(denominator);
            }
    }

    private static void ReadGregoryDistance(double parameter, bool start, bool end, Span<double> square)
    {
        var distance = start ? parameter : 1 - parameter;
        var rate = start ? 1d : -1d;
        if (start && end)
        {
            distance = parameter * (1 - parameter);
            rate = 1 - 2 * parameter;
        }
        square[0] = distance * distance;
        square[1] = 2 * distance * rate;
    }
}
