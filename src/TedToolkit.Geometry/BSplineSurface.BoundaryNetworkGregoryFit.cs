// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts graded cubic interpolation of the weighted network residual in solidcore/src/nurbs/network.rs::fit_weighted.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int GregoryDegree = 3;
    private const int AdditionalGregorySites = 64;

    private readonly record struct GregoryAxis(double[] Sites, double[] Knots)
    {
        internal int Count => Sites.Length + 2;

        internal (double Position, int Order) ReadDatum(int index) => index < Sites.Length ? (Sites[index], 0) :
            index == Sites.Length ? (0, 1) : (1, 1);
    }

    private static BSplineSurface FitGregoryCornerCorrection(GregoryCorrection source, CertifiedNetworkSites network,
        double size, double tolerance, CrossedCornerDifference corner, CancellationToken cancellationToken)
    {
        var cell = Math.Clamp(Math.Sqrt(tolerance / size) * .2, 1e-7, 1e-4);
        var u = ReadGregoryStations(network.U, source.AlongU.Patch.KnotsU, source.AlongV.Patch.KnotsU,
            source.AlongV.Start is not null, source.AlongV.End is not null, cell);
        var v = ReadGregoryStations(network.V, source.AlongU.Patch.KnotsV, source.AlongV.Patch.KnotsV,
            source.AlongU.Start is not null, source.AlongU.End is not null, cell);
        var capU = u.Count + AdditionalGregorySites;
        var capV = v.Count + AdditionalGregorySites;
        var positionTolerance = Math.Max(double.Epsilon, tolerance * .5);
        var derivativeTolerance = BoundaryFieldFitTolerance * size * .1;
        while (u.Count <= capU && v.Count <= capV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var axisU = ReadGregoryAxis(u);
            var axisV = ReadGregoryAxis(v);
            var patch = InterpolateGregoryCorrection(source, axisU, axisV, cancellationToken);
            var (splitU, splitV) = FindGregorySplits(patch, source, axisU.Sites, axisV.Sites, positionTolerance,
                derivativeTolerance, cancellationToken);
            if (splitU.Count == 0 && splitV.Count == 0)
                return patch;
            var prior = u.Count + v.Count;
            u.UnionWith(splitU);
            v.UnionWith(splitV);
            if (u.Count + v.Count == prior)
                break;
        }
        throw new GordonNetworkException(GordonNetworkFailure.BoundaryTwist, corner.U, corner.V);
    }

    private static SortedSet<double> ReadGregoryStations(double[] networkSites, ReadOnlySpan<double> knotsA,
        ReadOnlySpan<double> knotsB, bool atStart, bool atEnd, double cell)
    {
        var sites = new SortedSet<double>(networkSites);
        foreach (var knot in knotsA)
            Add(knot);
        foreach (var knot in knotsB)
            Add(knot);
        for (var step = cell; step < .25; step *= 2)
        {
            if (atStart)
                Add(step);
            if (atEnd)
                Add(1 - step);
        }
        return sites;

        void Add(double parameter)
        {
            if (sites.GetViewBetween(parameter - MinimumNetworkParameterGap, parameter + MinimumNetworkParameterGap).Count == 0)
                sites.Add(parameter);
        }
    }

    private static GregoryAxis ReadGregoryAxis(SortedSet<double> source)
    {
        var sites = source.ToArray();
        return new(sites, BSplineCurve.AverageInterpolationKnots(sites, GregoryDegree, startCount: 1, endCount: 1));
    }

    private static BSplineSurface InterpolateGregoryCorrection(GregoryCorrection source, GregoryAxis u, GregoryAxis v,
        CancellationToken cancellationToken)
    {
        var interim = new Point3d[u.Count * v.Count];
        var row = new Point3d[v.Sites.Length];
        Span<Vector3d> startV = stackalloc Vector3d[1];
        Span<Vector3d> endV = stackalloc Vector3d[1];
        for (var i = 0; i < u.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (position, order) = u.ReadDatum(i);
            for (var j = 0; j < row.Length; j++)
                row[j] = ReadGregoryDatum(source, position, v.Sites[j], order, 0).AsPoint();
            startV[0] = ReadGregoryDatum(source, position, 0, order, 1);
            endV[0] = ReadGregoryDatum(source, position, 1, order, 1);
            var fitted = BSplineCurve.SolveInterpolatingCurve(row, v.Sites, v.Knots, GregoryDegree, startV, endV, GregoryDegree - 1);
            fitted.ControlPoints.CopyTo(interim.AsSpan(i * v.Count, v.Count));
        }

        var result = new Point3d[interim.Length];
        var column = new Point3d[u.Sites.Length];
        Span<Vector3d> startU = stackalloc Vector3d[1];
        Span<Vector3d> endU = stackalloc Vector3d[1];
        for (var j = 0; j < v.Count; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < column.Length; i++)
                column[i] = interim[i * v.Count + j];
            startU[0] = interim[u.Sites.Length * v.Count + j].OffsetFrom(default);
            endU[0] = interim[(u.Sites.Length + 1) * v.Count + j].OffsetFrom(default);
            var fitted = BSplineCurve.SolveInterpolatingCurve(column, u.Sites, u.Knots, GregoryDegree, startU, endU, GregoryDegree - 1);
            for (var i = 0; i < u.Count; i++)
                result[i * v.Count + j] = fitted.ControlPoints[i];
        }
        return new(GregoryDegree, GregoryDegree, result, u.Knots, v.Knots);
    }

    private static Vector3d ReadGregoryDatum(GregoryCorrection source, double u, double v, int orderU, int orderV)
    {
        Span<Vector3d> values = stackalloc Vector3d[(orderU + 1) * (orderV + 1)];
        ReadGregoryCorrection(source, u, v, orderU, orderV, values);
        return values[^1];
    }

    private static (SortedSet<double> U, SortedSet<double> V) FindGregorySplits(BSplineSurface patch, GregoryCorrection source,
        double[] u, double[] v, double positionTolerance, double derivativeTolerance, CancellationToken cancellationToken)
    {
        var splitU = new SortedSet<double>();
        var splitV = new SortedSet<double>();
        Span<Vector3d> desired = stackalloc Vector3d[4];
        for (var i = 1; i < u.Length; i++)
            for (var j = 1; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var uCell = new ParameterInterval(u[i - 1], u[i]);
                var vCell = new ParameterInterval(v[j - 1], v[j]);
                for (var k = 1; k <= 3; k++)
                    for (var l = 1; l <= 3; l++)
                    {
                        var a = uCell.Evaluate(k * .25);
                        var b = vCell.Evaluate(l * .25);
                        ReadGregoryCorrection(source, a, b, 1, 1, desired);
                        var actual = patch.EvaluateWithDerivatives(a, b);
                        var badU = !(desired[2].Subtract(actual.DerivativeU).Length <= derivativeTolerance);
                        var badV = !(desired[1].Subtract(actual.DerivativeV).Length <= derivativeTolerance);
                        if (!(actual.Point.OffsetFrom(desired[0].AsPoint()).Length <= positionTolerance) && !badU && !badV)
                            badU = badV = true;
                        if (badU)
                            splitU.Add(uCell.Midpoint);
                        if (badV)
                            splitV.Add(vCell.Midpoint);
                    }
            }
        return (splitU, splitV);
    }
}
