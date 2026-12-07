// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the round/side-face intersection in SolidCore's blend/fillet_geom/p5.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadTransverseSetbackEnd(BSplineSurface round, BSplineSurface cap,
        double tolerance, [NotNullWhen(true)] out SetbackTrimTrace? trace)
    {
        trace = null;
        if (!AffineSurfaceChart.TryCreate(cap, out var chart))
            return false;
        var (u0, u1) = round.DomainU;
        var (v0, v1) = round.DomainV;
        if (round.KnotsU[0] != u0 || round.KnotsU[^1] != u1 ||
            round.KnotsV[0] != v0 || round.KnotsV[^1] != v1 || round.ControlPointCountV != round.DegreeV + 1)
            return false;
        foreach (var weight in round.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;

        // The homogeneous height is a tensor spline. Strict sign change at both
        // clamped ends and monotone U coefficient columns prove one root for every V.
        var countU = round.ControlPointCountU;
        var countV = round.ControlPointCountV;
        var initial = Height(0);
        var orientation = initial.Low > 0 ? 1 : initial.High < 0 ? -1 : 0;
        if (orientation == 0)
            return false;
        var previous = new RoundedInterval[countV];
        var coefficients = new RoundedInterval[countV];
        for (var j = 0; j < countV; j++)
        {
            previous[j] = orientation * Height(j);
            coefficients[j] = previous[j] - tolerance;
        }
        if (!IsPositive(coefficients, 8))
            return false;
        for (var i = 1; i < countU; i++)
        {
            for (var j = 0; j < countV; j++)
            {
                var current = orientation * Height(i * countV + j);
                coefficients[j] = previous[j] - current;
                previous[j] = current;
            }
            if (!IsPositive(coefficients, 8))
                return false;
        }
        for (var j = 0; j < countV; j++)
            coefficients[j] = -1 * previous[j] - tolerance;
        if (!IsPositive(coefficients, 8))
            return false;

        return TryFitSetbackTrim(t => Sample(t).Point, round, cap, tolerance, out trace, Sample);

        RoundedInterval Height(int index)
        {
            var point = round.ControlPoints[index];
            var origin = chart.Frame.Origin;
            var axis = chart.Frame.ZAxis;
            var height = ((RoundedInterval)point.X - origin.X) * axis.X
                + ((RoundedInterval)point.Y - origin.Y) * axis.Y
                + ((RoundedInterval)point.Z - origin.Z) * axis.Z;
            return height * (round.Weights.IsEmpty ? 1 : round.Weights[index]);
        }

        static bool IsPositive(ReadOnlySpan<RoundedInterval> controls, int depth)
        {
            var positive = true;
            foreach (var value in controls)
                positive &= value.Low > 0;
            if (positive || depth == 0 || controls[0].High <= 0 || controls[^1].High <= 0)
                return positive;
            // The cross-section is one Bézier span. Subdivide a mixed hull before
            // rejecting a polynomial whose endpoint and derivative signs may be certain.
            var work = controls.ToArray();
            var low = new RoundedInterval[controls.Length];
            var high = new RoundedInterval[controls.Length];
            low[0] = work[0];
            high[^1] = work[^1];
            for (var i = 1; i < controls.Length; i++)
            {
                for (var j = 0; j < controls.Length - i; j++)
                    work[j] = .5 * (work[j] + work[j + 1]);
                low[i] = work[0];
                high[^(i + 1)] = work[controls.Length - i - 1];
            }
            return IsPositive(low, depth - 1) && IsPositive(high, depth - 1);
        }

        SetbackMiterSample Sample(double t)
        {
            var v = double.Lerp(v0, v1, t);
            var lower = u0;
            var upper = u1;
            for (var i = 0; i < 64; i++)
            {
                var middle = double.Lerp(lower, upper, .5);
                if (!(lower < middle && middle < upper))
                    break;
                var point = round.Evaluate(middle, v);
                if (orientation * point.OffsetFrom(chart.Frame.Origin).Dot(chart.Frame.ZAxis) > 0)
                    lower = middle;
                else
                    upper = middle;
            }
            var u = double.Lerp(lower, upper, .5);
            var position = round.Evaluate(u, v);
            return new(position, new(u, v), chart.ParametersOf(position));
        }
    }
}
