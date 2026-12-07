// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfReparamMultKnots in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static partial class SplineArcLength
{
    internal static double[] Reparameterize(ReadOnlySpan<double> knots, int degree, double relativeTolerance,
        Func<ParameterInterval?, double, double> measure)
    {
        ValidateRelativeTolerance(relativeTolerance);
        var activeEnd = knots[^(degree + 1)];
        var sourceStart = knots[degree];
        var targetStart = 0d;
        var writeStart = 0;
        var length = new CompensatedSum();
        var mapped = new double[knots.Length];

        for (var i = degree + 1; i < knots.Length;)
        {
            var sourceEnd = knots[i];
            var next = i + 1;
            while (next < knots.Length && knots[next] == sourceEnd)
                next++;

            var last = sourceEnd == activeEnd;
            // At lower multiplicity, a control's basis can straddle the knot.
            if (sourceEnd > sourceStart && (last || next - i >= degree))
            {
                var sectionLength = measure(new ParameterInterval(sourceStart, sourceEnd), relativeTolerance);
                if (sectionLength == 0)
                    throw new ArithmeticException("A stationary section cannot be assigned a positive arc-length parameter span.");
                length.Add(sectionLength);
                var targetEnd = length.Value;
                if (!(targetEnd > targetStart && double.IsFinite(targetEnd)))
                    throw new ArithmeticException("The accumulated arc length cannot represent a distinct section boundary.");

                var writeEnd = last ? knots.Length : next;
                SplineKnots.MapAffine(knots[writeStart..writeEnd], mapped.AsSpan(writeStart, writeEnd - writeStart),
                    sourceStart, sourceEnd, new ParameterInterval(targetStart, targetEnd));
                sourceStart = sourceEnd;
                targetStart = targetEnd;
                writeStart = writeEnd;
            }
            if (last)
                break;
            i = next;
        }
        SplineKnots.ValidateMappedKnots(knots, mapped);
        return mapped;
    }
}
