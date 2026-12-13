// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the circular section clock and held contact curves in SolidCore's blend/fillet_geom.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static BSplineCurve CreateRetryRollingSectionClock(Point3d center, Vector3d first, Vector3d second, double radius)
    {
        // The procedural round uses one rational quadratic even beyond a quarter turn.
        // The general-purpose circular arc spline uses multiple spans and a different clock there.
        var half = first.Add(second).Scale(.5);
        var cosineSquared = half.Dot(half);
        if (!(cosineSquared > 0 && cosineSquared < 1 && double.IsFinite(cosineSquared)))
            throw new ArithmeticException("The retry round has no regular transverse section.");
        var a = center.Along(first, radius);
        var b = center.Along(first.Add(second), radius / (2 * cosineSquared));
        var c = center.Along(second, radius);
        return new BSplineCurve(2, [a, b, c], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(cosineSquared), 1]);
    }

    private static bool TryCertifyRoundIsocurve(BSplineCurve spatial, BSplineCurve iso,
        ParameterInterval range, ProceduralBlendSurface3d form, double within,
        CancellationToken cancellationToken, out double upperBound)
    {
        upperBound = 0;
        var formError = form.FormDeviationBound;
        var reach = ((RoundedInterval)within).TightSubtract(formError).Low;
        if (!(reach > 0) || spatial.Degree > 12 || iso.Degree > 12 ||
            spatial.ControlPoints.Length > 32768 || iso.ControlPoints.Length > 32768 ||
            !CurveGapQueries.TryProveSplineCorrespondence(spatial, iso, range, reach, cancellationToken, out var bound))
            return false;

        upperBound = ((RoundedInterval)bound).TightAdd(formError).High;
        return upperBound <= within;
    }
}
