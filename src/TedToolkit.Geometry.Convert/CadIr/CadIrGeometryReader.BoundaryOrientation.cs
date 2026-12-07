// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sampled loop orientation in SolidCore's STEP and CADIR topology exchange.

using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private int FindOuterRing(int first, int count, string face)
        {
            var outside = -1;
            for (var i = first; i < first + count; i++)
                if (IsCounterclockwise(_loops[i]))
                {
                    if (outside >= 0)
                        throw new JsonException($"CADIR face '{face}' has multiple counterclockwise boundary rings.");
                    outside = i;
                }
            return outside >= 0 ? outside : throw new JsonException($"CADIR face '{face}' has no counterclockwise boundary ring.");
        }

        private static bool IsCounterclockwise(LoopRecord loop)
        {
            const int samplesPerTrim = 16;
            Point2d? origin = null;
            Vector2d previous = default;
            var sum = new CompensatedSum();
            foreach (var trim in loop.Trims)
            {
                var curve = UvCurveConverter.ReadCurve((UvCurveRecord)trim.ParameterCurve);
                var range = trim.ParameterInterval ?? new(curve.DomainStart, curve.DomainEnd);
                for (var i = 0; i < samplesPerTrim; i++)
                {
                    var fraction = (double)i / samplesPerTrim;
                    if (trim.IsReversed)
                        fraction = 1 - fraction;
                    var t = range.Start + (range.End - range.Start) * fraction;
                    var point = curve.Evaluate(t, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                    origin ??= point;
                    var next = point.OffsetFrom(origin.Value);
                    sum.Add(previous.Cross(next));
                    previous = next;
                }
            }
            if (!double.IsFinite(sum.Value))
                throw new ArithmeticException("A CADIR boundary ring's signed area exceeds the finite range.");
            return sum.Value > 0;
        }
    }
}
