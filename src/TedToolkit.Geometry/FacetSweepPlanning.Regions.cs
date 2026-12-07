// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic ring provenance in SolidCore's faceted_exchange/sweep.rs. See NOTICE.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal static partial class FacetSweepPlanning
{
    private const double SamePoint = 1e-4;

    private static FacetSweepRegion? Region(FacetProfileExtrusion extrusion, int circleSamples, Func<Point2d, Point2d>? project = null)
    {
        bool Analytic(int i) => i < extrusion.AnalyticRings.AsSpan().Length && extrusion.AnalyticRings[i];
        var outer = PrepareRing(extrusion.Outer, true, Analytic(0), circleSamples, project);
        if (outer is null)
            return null;
        var holes = new List<FacetSweepRing>();
        for (var i = 0; i < extrusion.Holes.Length; i++)
        {
            if (PrepareRing(extrusion.Holes[i], false, Analytic(i + 1), circleSamples, project) is { } hole)
                holes.Add(hole);
        }
        return new(outer, holes.ToArray());
    }

    private static FacetSweepRing? PrepareRing(Point2d[] points, bool counterClockwise, bool analytic, int circleSamples,
        Func<Point2d, Point2d>? project)
    {
        var kept = new List<Point2d>();
        foreach (var original in points)
        {
            var point = project is null ? original : project(original);
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
                return null;
            if (kept.Count == 0 || Distance(kept[^1], point) > SamePoint)
                kept.Add(point);
        }
        while (kept.Count > 1 && Distance(kept[0], kept[^1]) <= SamePoint)
            kept.RemoveAt(kept.Count - 1);
        if (kept.Count < 3)
            return null;
        if (analytic && kept.Count == circleSamples && TryGetCircle(kept, out var center, out var radius))
            return new FacetSweepRing.Circle(center, radius, counterClockwise);
        var area = FacetPolygonTriangulation.SignedArea(CollectionsMarshal.AsSpan(kept));
        if (!double.IsFinite(area) || Math.Abs(area) <= 5e-10)
            return null;
        if ((area > 0) != counterClockwise)
            kept.Reverse();
        return new FacetSweepRing.Polygon(kept.ToArray());
    }

    private static bool TryGetCircle(List<Point2d> points, out Point2d center, out double radius)
    {
        var x = 0d;
        var y = 0d;
        foreach (var point in points)
        {
            x += point.X;
            y += point.Y;
        }
        center = new(x / points.Count, y / points.Count);
        radius = 0;
        foreach (var point in points)
            radius += Distance(point, center);
        radius /= points.Count;
        if (!(double.IsFinite(radius) && radius > 1e-6))
            return false;
        var tolerance = radius * 1e-6;
        var step = 2 * radius * Math.Sin(Math.PI / points.Count);
        for (var i = 0; i < points.Count; i++)
        {
            if (!(Math.Abs(Distance(points[i], center) - radius) <= tolerance &&
                Math.Abs(Distance(points[i], points[(i + 1) % points.Count]) - step) <= tolerance))
                return false;
        }
        return true;
    }

    private static double Distance(Point2d first, Point2d second) =>
        double.Hypot(first.X - second.X, first.Y - second.Y);
}
