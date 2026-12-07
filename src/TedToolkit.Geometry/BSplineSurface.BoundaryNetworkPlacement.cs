// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the midpoint targets and linear shifts in solidcore/src/nurbs/network.rs::placement.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static double PlaceBoundaryNetwork(BSplineCurve[] u, BSplineCurve[] v, double[][] parametersU,
        double[][] parametersV, BoundaryNetworkCrossing[,] crossings, int[] orderU, int[] orderV,
        double crossingTolerance, int collapsedU, int collapsedV, CrossedBoundaryConditions? conditions, CancellationToken cancellationToken,
        out double[] sitesU, out double[] sitesV)
    {
        sitesU = CommonBoundarySites(parametersU, collapsedU);
        sitesV = CommonBoundarySites(parametersV, collapsedV);
        var targetsU = new Point3d[v.Length];
        var targetsV = new Point3d[u.Length];
        var movement = 0d;
        for (var i = 0; i < u.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == collapsedU)
                continue;
            for (var j = 0; j < v.Length; j++)
                targetsU[j] = crossings[orderU[i], orderV[j]].Target;
            u[i] = Place(u[i], parametersU[i], sitesU, targetsU, i, orderU[i], alongU: true);
        }
        for (var j = 0; j < v.Length; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (j == collapsedV)
                continue;
            for (var i = 0; i < u.Length; i++)
                targetsV[i] = crossings[orderU[i], orderV[j]].Target;
            v[j] = Place(v[j], parametersV[j], sitesV, targetsV, j, orderV[j], alongU: false);
        }
        return movement;

        BSplineCurve Place(BSplineCurve original, double[] parameters, double[] sites, Point3d[] targets, int index,
            int authoredIndex, bool alongU)
        {
            var placed = PlaceBoundaryCurve(original, parameters, sites, targets, crossingTolerance,
                alongU ? authoredIndex : null, alongU ? null : authoredIndex, ref movement);
            var across = alongU ? conditions?.V : conditions?.U;
            if (across is not { UnitStrengthTransversals: { } reference })
                return placed;
            reference[index] = placed;
            return PlaceBoundaryCurveWithSpeed(original, parameters, sites, targets, across.Start?.Strength ?? 1,
                across.End?.Strength ?? 1, ref movement, cancellationToken);
        }
    }

    private static double[] CommonBoundarySites(double[][] parameters, int collapsed)
    {
        var sites = new double[parameters[0].Length];
        var count = collapsed < 0 ? parameters.Length : parameters.Length - 1;
        for (var curve = 0; curve < parameters.Length; curve++)
        {
            if (curve == collapsed)
                continue;
            for (var i = 1; i < sites.Length - 1; i++)
                sites[i] += parameters[curve][i] / count;
        }
        sites[^1] = 1;
        RequireNetworkOrder(sites);
        return sites;
    }

    private static BSplineCurve PlaceBoundaryCurve(BSplineCurve source, double[] witnessed, ReadOnlySpan<double> sites,
        ReadOnlySpan<Point3d> targets, double crossingTolerance, int? uIndex, int? vIndex, ref double movement)
    {
        var domain = new ParameterInterval(source.DomainStart, source.DomainEnd);
        var original = source.IsClamped ? source : source.Extract(domain);
        var firstGap = targets[0].OffsetFrom(original.Evaluate(domain.Min)).Length;
        var lastGap = targets[^1].OffsetFrom(original.Evaluate(domain.Max, SplineKnotSide.Left)).Length;
        var endGap = Math.Max(firstGap, lastGap);
        if (!(endGap <= crossingTolerance))
            throw new GordonNetworkException(GordonNetworkFailure.CrossingGap, uIndex, vIndex, deviationBound: endGap);
        (witnessed[0], witnessed[^1]) = (domain.Min, domain.Max);
        RequireNetworkOrder(witnessed);

        var shifts = new Vector3d[targets.Length];
        for (var i = 0; i < shifts.Length; i++)
            shifts[i] = targets[i].OffsetFrom(original.Evaluate(witnessed[i], SplineKnotSide.Left));

        // Full interior multiplicity lets the spline represent the piecewise affine shift exactly.
        var insertions = new List<double>();
        for (var i = 1; i < witnessed.Length - 1; i++)
            for (var copies = original.Knots.Count(witnessed[i]); copies < original.Degree; copies++)
                insertions.Add(witnessed[i]);
        var refined = original.InsertKnots(CollectionsMarshal.AsSpan(insertions));
        var controls = new Point3d[refined.ControlPoints.Length];
        var knots = refined.Knots;
        for (var i = 0; i < controls.Length; i++)
        {
            var at = knots[i + 1] == knots[i + refined.Degree] ? knots[i + 1] : refined.GetGrevilleAbscissa(i);
            var node = Array.BinarySearch(witnessed, at);
            if (node >= 0)
            {
                controls[i] = targets[node];
                continue;
            }
            var right = ~node;
            var left = right - 1;
            var fraction = (at - witnessed[left]) / (witnessed[right] - witnessed[left]);
            var delta = shifts[left].Scale(1 - fraction).Add(shifts[right].Scale(fraction));
            controls[i] = refined.ControlPoints[i].Along(delta, 1);
        }
        var moved = BSplineCurve.FromControlNet(refined.Degree, controls, knots);
        movement = Math.Max(movement, original.GetCertifiedDeviationBound(moved));
        if (sites.SequenceEqual(witnessed))
            return moved;

        var pieces = new BSplineJoinSegment[sites.Length - 1];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = new(moved.Extract(new(witnessed[i], witnessed[i + 1])).Reparameterize(new(sites[i], sites[i + 1])));
        return BSplineCurve.Join(pieces) ?? throw new ArithmeticException("The placed boundary curve could not be joined.");
    }
}
