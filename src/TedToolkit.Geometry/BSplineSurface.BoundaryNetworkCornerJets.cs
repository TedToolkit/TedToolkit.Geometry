// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common tensor operator in solidcore/src/nurbs/network.rs for compatible corner jets.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct CrossedCornerDifference(int U, int V);

    private static BSplineSurface CombineCrossedCornerCorrections(CrossedAxisFit alongU, CrossedAxisFit alongV,
        CertifiedNetworkSites sites, double size, double tolerance, CancellationToken cancellationToken)
    {
        CrossedCornerDifference? mismatch = null;
        var first = FitCrossedCornerFields(alongU.Start, alongV, sites.U, size, ref mismatch, cancellationToken);
        var last = FitCrossedCornerFields(alongU.End, alongV, sites.U, size, ref mismatch, cancellationToken);
        var common = FitPolynomialBoundaryLoft(ZeroBoundarySections(sites.V.Length), sites.V, first, last, alongU: true, cancellationToken);
        return mismatch is { } corner
            ? FitGregoryCornerCorrection(new(alongU, alongV, common), sites, size, tolerance, corner, cancellationToken)
            : CombinePolynomialSurfaceBlends(alongU.Patch, alongV.Patch, common, knotTolerance: 0);
    }

    private static BoundaryLoftFields? FitCrossedCornerFields(CrossedEndpointFit? u, CrossedAxisFit v, double[] sites,
        double size, ref CrossedCornerDifference? mismatch, CancellationToken cancellationToken)
    {
        if (u is null)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        Span<Vector3d> start = stackalloc Vector3d[v.Start is null ? 0 : 1];
        Span<Vector3d> end = stackalloc Vector3d[v.End is null ? 0 : 1];
        if (v.Start is { } first)
            start[0] = ReadCommonCornerTwist(u, first, size, ref mismatch);
        if (v.End is { } last)
            end[0] = ReadCommonCornerTwist(u, last, size, ref mismatch);
        var degree = Math.Min(3, sites.Length + start.Length + end.Length - 1);
        var knots = BSplineCurve.AverageInterpolationKnots(sites, degree, start.Length, end.Length);
        return new(BSplineCurve.SolveInterpolatingCurve(new Point3d[sites.Length], sites, knots, degree, start, end, degree - 1), null);
    }

    private static Vector3d ReadCommonCornerTwist(CrossedEndpointFit u, CrossedEndpointFit v, double size,
        ref CrossedCornerDifference? mismatch)
    {
        var first = u.Field.Residual.First.EvaluateJet(v.End.EndSite, v.End.EndSide).FirstDerivative;
        var second = v.Field.Residual.First.EvaluateJet(u.End.EndSite, u.End.EndSide).FirstDerivative;
        var scale = Math.Max(size, Math.Max(first.Length, second.Length));
        if (!(first.Subtract(second).Length <= BoundaryFieldFitTolerance * scale))
            mismatch ??= new(u.End.SectionIndex, v.End.SectionIndex);
        // Agreeing fields share the tensor exactly. Disagreeing fields use its mean at the corner.
        return first.Scale(.5).Add(second.Scale(.5));
    }
}
