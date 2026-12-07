// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the unconstrained-crossing end jets in solidcore/src/nurbs/network.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct BoundaryLoftFields(BSplineCurve First, BSplineCurve? Second)
    {
        internal int Order => Second is null ? 1 : 2;
    }

    private static BSplineSurface FitPolynomialBoundaryLoft(BSplineCurve[] sections, double[] sites, BoundaryLoftFields? start,
        BoundaryLoftFields? end, bool alongU, CancellationToken cancellationToken)
    {
        var input = new List<BSplineCurve>(sections);
        var firstField = Add(start);
        var lastField = Add(end);
        var compatible = BSplineCurve.MakeCompatible(CollectionsMarshal.AsSpan(input), knotTolerance: 0);
        var startOrder = start?.Order ?? 0;
        var endOrder = end?.Order ?? 0;
        var controlCount = sections.Length + startOrder + endOrder;
        var degree = Math.Min(3, controlCount - 1);
        var knots = BSplineCurve.AverageInterpolationKnots(sites, degree, startOrder, endOrder);
        var across = compatible[0];
        var acrossCount = across.ControlPoints.Length;
        if ((long)controlCount * acrossCount > Array.MaxLength)
            throw new ArithmeticException("The boundary loft control grid exceeds the supported size.");
        var net = new Point3d[controlCount * acrossCount];
        var points = new Point3d[sections.Length];
        Span<Vector3d> first = stackalloc Vector3d[2];
        Span<Vector3d> last = stackalloc Vector3d[2];
        for (var i = 0; i < acrossCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < points.Length; j++)
                points[j] = compatible[j].ControlPoints[i];
            for (var j = 0; j < startOrder; j++)
                first[j] = compatible[firstField + j].ControlPoints[i].OffsetFrom(default);
            for (var j = 0; j < endOrder; j++)
                last[j] = compatible[lastField + j].ControlPoints[i].OffsetFrom(default);
            var column = BSplineCurve.SolveInterpolatingCurve(points, sites, knots, degree, first[..startOrder], last[..endOrder],
                halfBand: degree - 1);
            for (var j = 0; j < controlCount; j++)
                net[j * acrossCount + i] = column.ControlPoints[j];
        }
        var surface = new BSplineSurface(degree, across.Degree, net, knots, across.Knots);
        return alongU ? surface.SwapUV() : surface;

        int Add(BoundaryLoftFields? fields)
        {
            var index = input.Count;
            if (fields is { } data)
            {
                input.Add(data.First);
                if (data.Second is { } second)
                    input.Add(second);
            }
            return index;
        }
    }
}
