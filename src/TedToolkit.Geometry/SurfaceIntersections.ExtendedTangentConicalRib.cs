// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the chamfer's plane cut in SolidCore's blend/fillet_geom/tangent_end_rib.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static ConePlaneIntersectionCurve FitExtendedTangentConeEnd(BSplineSurface surface, Point3d vertex,
        PlanarSurface3d plane, Vector3d normal, double tolerance)
    {
        var common = surface.CreateIsoCurveAtV(0);
        var wall = surface.CreateIsoCurveAtV(1);
        var closest = wall.SolvePoint(vertex, new(SingleResult: true));
        if (closest.Length != 1 || closest[0].IsRange)
            throw new ArithmeticException("The cap does not select one angular station on the chamfer.");
        var end = closest[0].Parameters.Min;
        var (onWall, tangent) = wall.EvaluateWithDerivative(end);
        if (Math.Abs(Height(onWall)) > tolerance / 8 ||
            Math.Abs(tangent.Dot(normal)) > 1e-10 * tangent.Length || end <= common.DomainStart)
            throw new ArithmeticException("The cap is not tangent to the chamfer's wall rail.");

        var hits = common.IntersectPlane(new(plane.Origin, normal), new ParameterInterval(common.DomainStart, end));
        if (hits.Length == 0 || hits[^1].IsRange || !(hits[^1].Parameters.Min < end))
            throw new ArithmeticException("The cap has no isolated crossing of the common rail.");
        var interval = new ParameterInterval(hits[^1].Parameters.Min, end);
        var cuts = common.Extract(interval).Knots.ToArray().Distinct().ToList();
        var heights = new List<double>();
        var weights = new List<double>();
        var sense = Math.Sign(Height(common.Evaluate(end)));
        if (sense == 0)
            throw new ArithmeticException("The terminal cone ruling lies in the cap.");

        // Along a ruling the signed plane height is affine in V. The two rails
        // share their rational U basis, so V is the quotient of two spline fields.
        for (var i = 1; i < cuts.Count; i++)
        {
            var span = new ParameterInterval(cuts[i - 1], cuts[i]);
            var a = common.Extract(span);
            var b = wall.Extract(span);
            if (!a.Weights.SequenceEqual(b.Weights))
                throw new ArithmeticException("The chamfer cap requires a shared rail denominator.");
            for (var j = i == 1 ? 0 : 1; j <= a.Degree; j++)
            {
                var first = sense * Height(a.ControlPoints[j]);
                var last = sense * Height(b.ControlPoints[j]);
                var delta = first - last;
                if (!(delta > tolerance / 8 && first >= -tolerance / 32 && last <= tolerance / 32))
                    throw new ArithmeticException("The cap leaves the retained span of the chamfer rulings.");
                heights.Add(Math.Clamp(first / delta, 0, 1));
                weights.Add(delta * (a.Weights.IsEmpty ? 1 : a.Weights[j]));
            }
        }
        heights[0] = 0;
        heights[^1] = 1;
        var trim = CreateAngularHeightTrim(cuts, heights.ToArray(), weights.ToArray(), common.Degree);
        var (boundary, _) = surface.ComposeHomogeneousTrim(trim);
        if (!boundary.TryToBSplineCurve(out var rib))
            throw new ArithmeticException("The chamfer cap rib is outside the finite range.");
        var (planeParameters, bound) = ProjectSectionToPlane(plane, rib, tolerance);
        return new(rib, trim, planeParameters, bound, false);

        double Height(Point3d point) => point.OffsetFrom(vertex).Dot(normal);
    }
}
