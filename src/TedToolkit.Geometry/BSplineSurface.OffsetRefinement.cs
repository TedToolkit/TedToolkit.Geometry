// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's inherited offset refinement in nurbs/srf_offset.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private BSplineSurface FitConditionedInheritedOffset(double distance, double tolerance, SplineSurfaceOffsetOptions options,
        double[] u, double[] v, CancellationToken cancellationToken)
    {
        const int maximumRefinements = 24;
        var maximumSampleError = .5 * tolerance;
        for (var iteration = 0; iteration < maximumRefinements; iteration++)
        {
            var points = ReadOffsetGridSamples(u, v, distance, cancellationToken);
            var fit = SimplifyOffsetFit(InterpolateGrid(points, u, v, options.DegreeU, options.DegreeV), .25 * tolerance);
            for (var i = 0; i < u.Length; i++)
                for (var j = 0; j < v.Length; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (IsInaccurate(u[i], v[j], points[i * v.Length + j]))
                        throw new ArithmeticException("The conditioned offset exceeds its fitting tolerance at a grid sample.");
                }

            var refineU = new bool[u.Length - 1];
            var refineV = new bool[v.Length - 1];
            for (var i = 0; i < refineU.Length; i++)
            {
                var um = double.Lerp(u[i], u[i + 1], .5);
                for (var j = 0; j < refineV.Length; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var vm = double.Lerp(v[j], v[j + 1], .5);
                    var badU = NeedsRefinement(um, v[j]) || NeedsRefinement(um, v[j + 1]);
                    var badV = NeedsRefinement(u[i], vm) || NeedsRefinement(u[i + 1], vm);
                    var badInterior = !badU && !badV && NeedsRefinement(um, vm);
                    refineU[i] |= badU || badInterior;
                    refineV[j] |= badV || badInterior;
                }
            }
            var addU = refineU.AsSpan().Count(true);
            var addV = refineV.AsSpan().Count(true);
            if (addU == 0 && addV == 0)
                return fit;
            if ((long)(u.Length + addU) * (v.Length + addV) > OffsetGridTarget)
                throw new ArithmeticException("The conditioned offset exceeded the sample budget during refinement.");
            u = RefineOffsetSites(u, refineU, addU);
            v = RefineOffsetSites(v, refineV, addV);

            bool NeedsRefinement(double a, double b)
            {
                var point = EvaluateOffsetNormal(a, b, SplineKnotSide.Right, SplineKnotSide.Right, out var normal);
                return IsInaccurate(a, b, DisplaceOffsetPoint(point, normal, distance));
            }

            bool IsInaccurate(double a, double b, Point3d expected) =>
                !(fit.Evaluate(a, b).OffsetFrom(expected).Length <= maximumSampleError);
        }
        throw new ArithmeticException("The conditioned offset did not converge within the refinement limit.");
    }

    private static double[] RefineOffsetSites(double[] sites, bool[] refine, int additions)
    {
        if (additions == 0)
            return sites;
        var refined = new double[sites.Length + additions];
        refined[0] = sites[0];
        var index = 1;
        for (var i = 0; i < refine.Length; i++)
        {
            if (refine[i])
            {
                var point = double.Lerp(sites[i], sites[i + 1], .5);
                if (!(sites[i] < point && point < sites[i + 1]))
                    throw new ArithmeticException("The offset sample interval cannot be subdivided in double precision.");
                refined[index++] = point;
            }
            refined[index++] = sites[i + 1];
        }
        return refined;
    }
}
