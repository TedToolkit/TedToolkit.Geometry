// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfToPtsAndBoundary, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static BSplineSurface FitSubsurfaceGrid(Point3d[] points, double[] u, double[] v,
        BSplineCurve[] uEdges, BSplineCurve[] vEdges, int countU, int countV, bool allowNewKnots)
    {
        var pu = uEdges[0].Degree;
        var pv = vEdges[0].Degree;
        var ku = ChooseSubsurfaceFitKnots(u, uEdges[0].Knots, pu, Math.Min(countU, u.Length - 1), allowNewKnots);
        var kv = ChooseSubsurfaceFitKnots(v, vEdges[0].Knots, pv, Math.Min(countV, v.Length - 1), allowNewKnots);
        var fit = FitGrid(points, u, v, ku.Length - pu - 1, kv.Length - pv - 1, pu, pv,
            leastSquares: true, knotsU: ku, knotsV: kv);
        fit = fit.InsertKnotsU(MissingSubsurfaceKnots(fit.KnotsU, uEdges[0].Knots))
            .InsertKnotsV(MissingSubsurfaceKnots(fit.KnotsV, vEdges[0].Knots));
        var addU = MissingSubsurfaceKnots(uEdges[0].Knots, fit.KnotsU);
        var addV = MissingSubsurfaceKnots(vEdges[0].Knots, fit.KnotsV);
        var bottom = uEdges[0].InsertKnots(addU);
        var top = uEdges[1].InsertKnots(addU);
        var left = vEdges[0].InsertKnots(addV);
        var right = vEdges[1].InsertKnots(addV);
        var pointsWithEdges = fit.ControlPoints.ToArray();
        var nu = fit.ControlPointCountU;
        var nv = fit.ControlPointCountV;
        for (var i = 0; i < nu; i++)
        {
            pointsWithEdges[i * nv] = bottom.ControlPoints[i];
            pointsWithEdges[i * nv + nv - 1] = top.ControlPoints[i];
        }
        left.ControlPoints.CopyTo(pointsWithEdges);
        right.ControlPoints.CopyTo(pointsWithEdges.AsSpan((nu - 1) * nv));
        return new(pu, pv, pointsWithEdges, fit.KnotsU, fit.KnotsV);
    }

    private static double[] ChooseSubsurfaceFitKnots(ReadOnlySpan<double> sites, ReadOnlySpan<double> edgeKnots,
        int degree, int count, bool allowNewKnots)
    {
        for (; count > degree; count--)
        {
            var ideal = BSplineCurve.ApproximationKnots(sites, count, degree);
            var search = BSplineCurve.ApproximationKnots(sites, count, degree - 1);
            var cursor = degree + 1;
            var accepted = true;
            for (var knot = degree + 1; knot < count; knot++)
            {
                var target = ideal[knot];
                const double portion = .8;
                var lower = (1 - portion) * target + portion * search[knot - 1];
                var upper = (1 - portion) * target + portion * search[knot];
                while (cursor < edgeKnots.Length && edgeKnots[cursor] <= lower)
                    cursor++;
                var nearest = upper - lower;
                var selected = -1;
                while (cursor < edgeKnots.Length && edgeKnots[cursor] < upper)
                {
                    var distance = Math.Abs(target - edgeKnots[cursor]);
                    if (distance < nearest)
                        (selected, nearest) = (cursor, distance);
                    cursor++;
                }
                if (selected >= 0)
                    ideal[knot] = edgeKnots[selected];
                else if (!allowNewKnots)
                {
                    accepted = false;
                    break;
                }
            }
            if (accepted)
                return allowNewKnots ? ideal : AddEligibleSubsurfaceKnots(ideal, sites, edgeKnots, degree);
        }
        throw new ArithmeticException("A subsurface fitting knot vector could not be selected.");
    }

    private static double[] AddEligibleSubsurfaceKnots(double[] current, ReadOnlySpan<double> sites,
        ReadOnlySpan<double> edgeKnots, int degree)
    {
        var neededPerSide = 2 * (degree + 1);
        var knots = new List<double>(current);
        while (true)
        {
            var inserted = false;
            var siteStart = 0;
            var edgeStart = degree + 1;
            for (var span = degree; span < knots.Count - degree - 1; span++)
            {
                var start = knots[span];
                var end = knots[span + 1];
                if (start == end)
                    continue;
                while (sites[siteStart] <= start)
                    siteStart++;
                while (edgeKnots[edgeStart] <= start)
                    edgeStart++;
                var siteEnd = siteStart;
                while (sites[siteEnd] < end)
                    siteEnd++;
                if (siteEnd - siteStart <= 2 * neededPerSide + 1 || edgeKnots[edgeStart] >= end)
                    continue;

                var middle = (siteStart + siteEnd - 1) / 2;
                var median = (siteEnd - siteStart) % 2 == 1 ? sites[middle] : .5 * (sites[middle] + sites[middle + 1]);
                var nearest = edgeKnots[edgeStart];
                for (var i = edgeStart + 1; edgeKnots[i] < end; i++)
                    if (Math.Abs(edgeKnots[i] - median) < Math.Abs(nearest - median))
                        nearest = edgeKnots[i];
                var site = siteStart;
                while (site < siteEnd && sites[site] < nearest)
                    site++;
                if (site - siteStart < neededPerSide || siteEnd - site < neededPerSide)
                    continue;
                knots.Insert(++span, nearest);
                inserted = true;
            }
            if (!inserted)
                return knots.ToArray();
        }
    }

    private static double[] MissingSubsurfaceKnots(ReadOnlySpan<double> existing, ReadOnlySpan<double> required)
    {
        var missing = new List<double>();
        var index = 0;
        foreach (var knot in required)
        {
            while (index < existing.Length && existing[index] < knot)
                index++;
            if (index < existing.Length && existing[index] == knot)
                index++;
            else
                missing.Add(knot);
        }
        return missing.ToArray();
    }
}
