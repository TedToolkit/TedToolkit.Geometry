// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_PERSPECTIVE_INTERSECT in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private ProjectedCurveIntersections IntersectPerspectivePair(BSplineCurve other, PlaneProjection3d projection,
        double tolerance, ParameterInterval first, ParameterInterval second, bool self)
    {
        if (!HomogeneousBSplineCurve.TryGetPerspectiveNormal(projection, out var normal))
            throw new ArgumentException("The perspective projection requires a finite eye off the projection plane.", nameof(projection));
        if (self && first.Length == 0)
            return new([], [], true);

        var axes = ProjectionCoordinates.Create(normal);
        var imageA = PreparePerspectiveImage(first, projection, axes);
        var imageB = self ? imageA : other.PreparePerspectiveImage(second, projection, axes);
        var metric = new PointQueryMetric(default);
        var (a, b, scale) = NormalizeCurvePair(imageA, imageB, imageA.Evaluate(first.Min), metric, frame: null);
        var normalizedTolerance = Math.Min(4, tolerance / scale);
        return new ProjectedIntersectionSearch(this, other, metric, scale, normalizedTolerance, self, measureInImage: true)
            .Run(a, b, first, second);
    }

    private BSplineCurve PreparePerspectiveImage(ParameterInterval interval, PlaneProjection3d projection, ProjectionCoordinates axes)
    {
        // Extract before projecting so the weights outside the requested interval cannot cross the eye plane.
        var source = interval.Length == 0 ? MakePointInterval() : Extract(interval);
        if (!HomogeneousBSplineCurve.TryProjectControlNet(projection, source.Degree, source.Knots, [], source.ControlPoints,
                source.Weights, out var homogeneous, (axes.X, axes.Y)))
            throw new ArithmeticException("The requested perspective projection has no representable homogeneous control net.");
        return homogeneous.ToFiniteCartesianSpline();

        BSplineCurve MakePointInterval()
        {
            var t = interval.Min;
            if (t == DomainStart || t == DomainEnd || !HasPointQueryBreak(t))
            {
                var point = Evaluate(t);
                return new(1, [point, point], [DomainStart, DomainStart, DomainEnd, DomainEnd]);
            }

            var left = Evaluate(t, SplineKnotSide.Left);
            var right = Evaluate(t, SplineKnotSide.Right);
            return FromControlNet(1, [left, left, right, right], [DomainStart, DomainStart, t, t, DomainEnd, DomainEnd]);
        }
    }
}
