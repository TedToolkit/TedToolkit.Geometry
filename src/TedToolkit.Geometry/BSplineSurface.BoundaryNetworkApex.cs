// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts PointCurve and the two-family apex placement in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static int ReadBoundaryNetworkApex(ReadOnlySpan<BoundaryNetworkCurve> curves, bool alongU)
    {
        var apex = -1;
        for (var i = 0; i < curves.Length; i++)
            if (curves[i]?.IsCollapsedPoint == true)
            {
                if (apex >= 0)
                    throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, alongU, i);
                apex = i;
            }
        return apex;
    }

    private static BoundaryNetworkCrossing FindBoundaryApexCrossing(BSplineCurve apex, BSplineCurve transverse,
        double tolerance, int uIndex, int vIndex, bool apexAlongU)
    {
        var point = apex.ControlPoints[0];
        var crossings = transverse.SolvePoint(point, new(CurvePointQuery.Intersect, tolerance));
        if (crossings.Length != 1 || crossings[0].IsRange)
            throw new GordonNetworkException(GordonNetworkFailure.CrossingCount, uIndex, vIndex, crossings.Length);
        var parameter = crossings[0].Parameters.Min;
        return apexAlongU ? new(0, parameter, point) : new(parameter, 0, point);
    }

    private static CertifiedNetworkSites PlacedBoundarySites(double[] sitesU, double[] sitesV) => new(sitesU, sitesV,
        Enumerable.Repeat(sitesU, sitesV.Length).ToArray(), Enumerable.Repeat(sitesV, sitesU.Length).ToArray());
}
