// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-interval coincidence checks in surface/surface/p6.rs and topology/face/curve_on.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static IEnumerable<CurveOnSurface> ReadCoincidentProjections(BSplineSurface surface, ICurve3d curve, ParameterInterval interval,
        double tolerance, bool requireTangency, CancellationToken cancellationToken)
    {
        var fitTolerance = tolerance / 4;
        if (fitTolerance == 0)
            yield break;
        var drops = surface.DropCurve(curve, SurfaceCurveDropBranchSelection.AllClosest, fitTolerance, interval, surfaceDomain: null,
            keepDistant: true, cancellationToken);
        foreach (var drop in drops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (drop.MaximumSampledDistance <= tolerance &&
                HasCoincidentSamples(curve, drop.Trace, interval, tolerance, requireTangency, cancellationToken))
                yield return drop.Trace;
        }
    }

    private static bool HasCoincidentSamples(ICurve3d curve, CurveOnSurface trace, ParameterInterval interval, double tolerance,
        bool requireTangency,
        CancellationToken cancellationToken)
    {
        var degree = curve switch
        {
            BSplineCurve spline => spline.Degree,
            HomogeneousBSplineCurve homogeneous => homogeneous.Degree,
            Line3d or LineSegment3d or Polyline3d => 1,
            _ => 3
        };
        var count = 2 * (degree + 5);
        for (var i = 0; i <= count; i++)
            if (!CheckSample(interval.Evaluate((double)i / count), i == count ? SplineKnotSide.Left : SplineKnotSide.Right))
                return false;

        var previous = interval.Min;
        foreach (var knot in trace.ParameterCurve.Knots)
        {
            if (knot <= previous || knot > interval.Max)
                continue;
            if (!CheckSample(double.Lerp(previous, knot, .5), SplineKnotSide.Right) || !CheckSample(knot, SplineKnotSide.Left) ||
                knot < interval.Max && !CheckSample(knot, SplineKnotSide.Right))
                return false;
            previous = knot;
        }
        return true;

        bool CheckSample(double parameter, SplineKnotSide side)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = curve.EvaluateJet(parameter, side);
            if (!(source.Position.OffsetFrom(trace.Evaluate(parameter, side)).Length <= tolerance))
                return false;
            if (!requireTangency || source.FirstDerivative == default)
                return true;
            var parameters = trace.EvaluateUv(parameter, side);
            return trace.SurfaceDomain.Contains(parameters) &&
                trace.Surface.TryEvaluateNormal(parameters.X, parameters.Y, out var normal) &&
                IsCoincidentTangent(source.FirstDerivative, normal);
        }
    }

    private static bool IsCoincidentTangent(Vector3d tangent, Vector3d normal) =>
        tangent == default || tangent.TryNormalizeDirection(out var direction) && Math.Abs(direction.Dot(normal)) < .017;
}
