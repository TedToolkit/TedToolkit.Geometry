// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curved_least and along_edge in SolidCore's blend/blend_corner/setback.rs.

namespace TedToolkit.Geometry;

internal static partial class SetbackCorner
{
    internal static SetbackDistances[]? ReadCurvedDistances(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackEdge> edges,
        ReadOnlySpan<BrepEdge> guides, BrepVertexId vertex, Point3d origin, bool convex, double tolerance)
    {
        if (edges.Length != guides.Length)
            throw new ArgumentException("Each rounded edge needs its original guide.", nameof(guides));
        var incident = ReadIncidentEdges(faces.Length, edges);
        var least = new double[edges.Length];
        var side = convex ? 1 : -1;
        for (var i = 0; i < faces.Length; i++)
        {
            var (a, b) = incident[i];
            var left = faces[OtherFace(edges[a], i)];
            var right = faces[OtherFace(edges[b], i)];
            if (!TryReadCrossing(faces[i], left, right, side * edges[a].Radius, side * edges[b].Radius,
                    origin, out var first, out var second) ||
                !TryMeasureStation(guides[a], vertex, first, tolerance, out var alongFirst) ||
                !TryMeasureStation(guides[b], vertex, second, tolerance, out var alongSecond))
                return null;
            least[a] = Math.Max(least[a], alongFirst);
            least[b] = Math.Max(least[b], alongSecond);
        }
        return ApplyDistanceRule(edges, least);

        static int OtherFace(SetbackEdge edge, int face) => edge.FirstFace == face ? edge.SecondFace : edge.FirstFace;
    }

    private static bool TryReadCrossing(SetbackFace support, SetbackFace first, SetbackFace second,
        double firstRadius, double secondRadius, Point3d origin, out Point3d firstCenter, out Point3d secondCenter)
    {
        firstCenter = secondCenter = default;
        var scale = Math.Max(1, Math.Max(Math.Abs(firstRadius), Math.Abs(secondRadius)));
        var worldSize = Math.Max(scale, origin.OffsetFrom(default).Length);
        worldSize = Math.Max(worldSize, Math.Max(Size(support.Surface), Math.Max(Size(first.Surface), Size(second.Surface))));
        var h = 1e-6 * scale;
        var x = new Vector3d(h, 0, 0);
        var y = new Vector3d(0, h, 0);
        var z = new Vector3d(0, 0, h);
        var p = origin;
        for (var i = 0; i < 60; i++)
        {
            var f = Residual(p, out var a, out var b);
            if (Math.Abs(f.X) + Math.Abs(f.Y) + Math.Abs(f.Z) <= 1e-13 * worldSize)
            {
                firstCenter = a;
                secondCenter = b;
                return true;
            }
            var dx = Difference(x);
            var dy = Difference(y);
            var dz = Difference(z);
            var determinant = dx.Dot(dy.Cross(dz));
            if (!(Math.Abs(determinant) > 1e-12 && double.IsFinite(determinant)))
                return false;
            var step = new Vector3d(f.Dot(dy.Cross(dz)), dx.Dot(f.Cross(dz)), dx.Dot(dy.Cross(f))).Divide(determinant);
            p = p.Along(step, -1);
            if (!p.IsFinite)
                return false;
        }
        return false;

        Vector3d Difference(Vector3d axis) => Residual(p.Along(axis, 1), out _, out _)
            .Subtract(Residual(p.Along(axis, -1), out _, out _)).Divide(2 * h);

        Vector3d Residual(Point3d point, out Point3d a, out Point3d b)
        {
            var (distance, normal) = support.GetSignedDistance(point);
            a = point.Along(normal, -firstRadius);
            b = point.Along(normal, -secondRadius);
            return new(distance, first.GetSignedDistance(a).Distance + firstRadius,
                second.GetSignedDistance(b).Distance + secondRadius);
        }

        static double Size(ISurface3d surface) => (surface switch
        {
            PlanarSurface3d plane => plane.Origin,
            CylinderSurface3d cylinder => cylinder.Frame.Origin,
            ConeSurface3d cone => cone.Frame.Origin,
            SphereSurface3d sphere => sphere.Frame.Origin,
            _ => default,
        }).OffsetFrom(default).Length;
    }

    private static bool TryMeasureStation(BrepEdge edge, BrepVertexId vertex, Point3d center, double tolerance, out double distance)
    {
        distance = 0;
        var start = edge.StartVertex == vertex ? edge.Interval.Min : edge.Interval.Max;
        var parameter = start;
        for (var i = 0; i < 60; i++)
        {
            var jet = edge.Curve.EvaluateJet(parameter, parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            var delta = center.OffsetFrom(jet.Position);
            var speed = jet.FirstDerivative.LengthSquared;
            var derivative = delta.Dot(jet.SecondDerivative) - speed;
            if (!(Math.Abs(derivative) > 0 && double.IsFinite(derivative)))
                return false;
            var step = delta.Dot(jet.FirstDerivative) / derivative;
            if (!double.IsFinite(step))
                return false;
            parameter = edge.Interval.Clamp(parameter - step);
            if (Math.Abs(step) * Math.Sqrt(speed) <= .001 * tolerance)
                break;
        }
        distance = BrepCurveGeometry.GetLength(edge with { Interval = new(start, parameter) }, .001 * tolerance);
        return true;
    }
}
