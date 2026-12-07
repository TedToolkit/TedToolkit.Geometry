// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the derivative-sign certificate in solidcore/src/curve/curve/projected_pair_monotone.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CertifiedProjectedCurveMaxima
{
    private static CurvePairMaximum[] SolveMonotone(CornerQuery query, HomogeneousBSplineCurve? first, HomogeneousBSplineCurve? second)
    {
        const int maximumDepth = 20;
        const int maximumVisits = 4096;
        const int maximumDegree = 18;
        if (first is null || second is null || first.Degree != second.Degree ||
            !first.Knots.SequenceEqual(second.Knots) || !first.ControlPoints.SequenceEqual(second.ControlPoints))
            throw Refused("The curve pair is outside the certified affine and identical-spline classes.");
        if (first.Degree > maximumDegree)
            throw Refused("The spline degree exceeds the derivative certificate's limit.");
        foreach (var control in first.ControlPoints)
            if (!(control.Weight > 0))
                throw Refused("The spline requires positive weights.");

        var a = query.FirstRange;
        var b = query.SecondRange;
        var union = new ParameterInterval(Math.Min(a.Min, b.Min), Math.Max(a.Max, b.Max));
        if (FindOnlyKnotSpan(first, union) < 0 ||
            CurveTaylorSpan.Read(first, union, default, continuity: 0) is not [var span])
            throw Refused("Identical splines require one continuous knot span across both search intervals.");

        var normal = query.Normal;
        ReadOnlySpan<bool> zeroRows = [normal.Y == 0 && normal.Z == 0, normal.X == 0 && normal.Z == 0, normal.X == 0 && normal.Y == 0];
        Span<int> signs = stackalloc int[3];
        signs.Clear();
        var pending = new Stack<(ParameterInterval Range, int Depth)>();
        pending.Push((union, 0));
        var visits = 0;
        while (pending.TryPop(out var cell))
        {
            query.Cancellation.ThrowIfCancellationRequested();
            if (++visits > maximumVisits)
                throw Refused("The monotonicity proof exhausted its interval budget.");
            var range = cell.Range;
            if (!span.TryRead(range.Min, range.Max, out var jet))
                throw Refused("The projected derivative has no finite enclosure.");
            var projected = query.Project(jet.Read(1));
            if (!projected.IsFinite)
                throw Refused("The projected derivative has no finite enclosure.");
            var unresolved = false;
            for (var i = 0; i < signs.Length; i++)
            {
                if (zeroRows[i])
                    continue;
                var component = i == 0 ? projected.X : i == 1 ? projected.Y : projected.Z;
                var direction = component.Low > 0 ? 1 : component.High < 0 ? -1 : 0;
                if (direction == 0)
                    unresolved = true;
                else if (signs[i] != 0 && signs[i] != direction)
                    throw Refused("A projected coordinate changes its derivative sign.");
                else
                    signs[i] = direction;
            }
            if (!unresolved)
                continue;
            var middle = range.Midpoint;
            if (cell.Depth == maximumDepth || !(middle > range.Min && middle < range.Max))
                throw Refused("The projected coordinate signs remain unresolved.");
            pending.Push((new(middle, range.Max), cell.Depth + 1));
            pending.Push((new(range.Min, middle), cell.Depth + 1));
        }

        return query.Construct(At, At, (s, t, _) =>
            s < t && s == a.Min && t == b.Max || s > t && s == a.Max && t == b.Min);

        Vector At(double parameter) => span.TryReadPoint((Interval)parameter, parameter, out var point) ? point :
            throw Refused("A spline endpoint has no finite enclosure.");
    }
}
