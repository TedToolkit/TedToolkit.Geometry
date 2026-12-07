// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts net_distance in SolidCore's surface/procedural_blend/corner.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool CertifyCornerNet(BSplineSurface rule, double tolerance)
    {
        var limit = ((Interval)tolerance).Square().Low;
        for (var swap = 0; swap < 2; swap++)
        {
            var oriented = swap == 0 ? rule : rule.SwapUV();
            if (oriented.DomainU != DomainU || oriented.DomainV != DomainV)
                continue;
            for (var reverseU = 0; reverseU < 2; reverseU++)
            {
                var first = reverseU == 0 ? oriented : oriented.ReverseU();
                if (CertifyCornerOrientation(first, tolerance, limit) || CertifyCornerOrientation(first.ReverseV(), tolerance, limit))
                    return true;
            }
        }
        return false;
    }

    internal bool CertifyCorrespondingForm(BSplineSurface rule, double tolerance) =>
        DomainU == rule.DomainU && DomainV == rule.DomainV &&
        CertifyCornerOrientation(rule, tolerance, ((Interval)tolerance).Square().Low);

    private bool CertifyCornerOrientation(BSplineSurface rule, double tolerance, double limit)
    {
        if (DegreeU == rule.DegreeU && DegreeV == rule.DegreeV &&
            KnotsU.SequenceEqual(rule.KnotsU) && KnotsV.SequenceEqual(rule.KnotsV) &&
            Weights.SequenceEqual(rule.Weights) && ControlPoints.SequenceEqual(rule.ControlPoints))
            return true;

        var domain = ActiveSurfaceBounds;
        foreach (var u in new[] { domain.U.Min, domain.U.Max })
            foreach (var v in new[] { domain.V.Min, domain.V.Max })
                if (!(Evaluate(u, v).OffsetFrom(rule.Evaluate(u, v)).Length <= tolerance))
                    return false;

        var origin = rule.Evaluate(domain.U.Min, domain.V.Min);
        var uCuts = CommonPatchCuts(KnotsU, rule.KnotsU, domain.U);
        var vCuts = CommonPatchCuts(KnotsV, rule.KnotsV, domain.V);
        for (var i = 1; i < uCuts.Length; i++)
            for (var j = 1; j < vCuts.Length; j++)
            {
                var tile = new Bounds2d(uCuts[i - 1], vCuts[j - 1], uCuts[i], vCuts[j]);
                var u = tile.U.Midpoint;
                var v = tile.V.Midpoint;
                var a = ExtractSectionControls(this, tile, SplineBasis.FindSpan(KnotsU, DegreeU, u),
                    SplineBasis.FindSpan(KnotsV, DegreeV, v), origin, 1);
                var b = ExtractSectionControls(rule, tile, SplineBasis.FindSpan(rule.KnotsU, rule.DegreeU, u),
                    SplineBasis.FindSpan(rule.KnotsV, rule.DegreeV, v), origin, 1);
                if (!CertifyRationalPatch(a, b, DegreeU, DegreeV, rule.DegreeU, rule.DegreeV, limit))
                    return false;
            }
        return true;
    }

    private static double[] CommonPatchCuts(ReadOnlySpan<double> a, ReadOnlySpan<double> b, ParameterInterval domain)
    {
        var cuts = new SortedSet<double> { domain.Min, domain.Max };
        AddKnots(a);
        AddKnots(b);
        return cuts.ToArray();

        void AddKnots(ReadOnlySpan<double> knots)
        {
            foreach (var knot in knots)
                if (knot > domain.Min && knot < domain.Max)
                    cuts.Add(knot);
        }
    }
}
