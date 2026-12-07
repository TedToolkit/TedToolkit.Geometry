// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Bounds the inserted strip against other faces before the local blend stitch in SolidCore.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct OpenBlendProjection(RoundedVector3d Origin, RoundedVector3d Axis)
    {
        internal static bool TryCreate(BSplineSurface blend, out OpenBlendProjection projection)
        {
            projection = default;
            var points = blend.ControlPoints;
            var stride = blend.ControlPointCountV;
            var origin = points[0];
            var chord = points[stride - 1].OffsetFrom(origin);
            var rail = points[^stride].OffsetFrom(origin);
            if (!rail.Cross(chord).TryNormalizeDirection(out var axis))
                return false;
            projection = new(new(origin), new(axis));
            return true;
        }

        internal RoundedInterval OfBoundary(Brep body, PlanarTaperFace face)
        {
            var result = Project(face.Corners);
            foreach (var use in face.Uses)
            {
                var edge = body.GetEdge(use.Edge);
                if (edge.Curve is BSplineCurve spline)
                    result = result.Hull(Project(spline.Extract(edge.Interval).ControlPoints));
            }
            return result;
        }

        internal RoundedInterval OfSurface(BSplineSurface surface)
        {
            var points = surface.ControlPoints;
            var weights = surface.Weights;
            var knots = surface.KnotsV;
            if (surface.DegreeV != 2 || surface.ControlPointCountV != 3 ||
                knots[0] != knots[2] || knots[3] != knots[5])
                return Project(points);

            // Subdivide each rational quadratic row at its midpoint. The projected hull of
            // the refined controls excludes the old corner even when an original control lies there.
            var result = Project(points[0]);
            for (var i = 0; i < points.Length; i += 3)
            {
                RoundedInterval a = weights.IsEmpty ? 1 : weights[i];
                RoundedInterval b = weights.IsEmpty ? 1 : weights[i + 1];
                RoundedInterval c = weights.IsEmpty ? 1 : weights[i + 2];
                var p = Project(points[i]);
                var q = Project(points[i + 1]) * b;
                var r = Project(points[i + 2]);
                var pa = p * a;
                var rc = r * c;
                result = result.Hull(p).Hull((pa + q) / (a + b))
                    .Hull((pa + q + q + rc) / (a + b + b + c))
                    .Hull((q + rc) / (b + c)).Hull(r);
            }
            return result;
        }

        internal static bool HasGap(RoundedInterval a, RoundedInterval b, double tolerance) =>
            (a - b).Low > tolerance || (b - a).Low > tolerance;

        private RoundedInterval Project(ReadOnlySpan<Point3d> points)
        {
            var range = Project(points[0]);
            foreach (var point in points[1..])
                range = range.Hull(Project(point));
            return range;
        }

        private RoundedInterval Project(Point3d point) => (new RoundedVector3d(point) - Origin).Dot(Axis);
    }
}
