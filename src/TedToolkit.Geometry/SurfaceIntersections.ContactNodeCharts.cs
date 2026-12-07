// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the corner copies searched by find_tangent_curves in tangent_curves.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplineContactSearch
    {
        private ContactNodeChart[] ReadNodeCharts(ContactStation node, double sign)
        {
            var charts = new List<ContactNodeChart> { new(node, Probe(node, SplineContactTraceMode.Crossing, sign).Directions.ToArray()) };
            var firstSites = ReadEquivalentBoundarySites(first, firstDomain, node.Site.First, node.Point);
            var secondSites = ReadEquivalentBoundarySites(second, secondDomain, node.Site.Second, node.Point);
            foreach (var a in firstSites)
            foreach (var b in secondSites)
            {
                Cancellation.ThrowIfCancellationRequested();
                var site = new SectionUvPair(a, b);
                if (site == node.Site || !TryRead(site, out var alternate) || alternate.Gap.Length > Tolerance)
                    continue;
                var probe = Probe(alternate, SplineContactTraceMode.Crossing, GetNormalSign(alternate));
                if (!probe.Directions.IsEmpty)
                    charts.Add(new(alternate, probe.Directions.ToArray()));
            }
            return charts.ToArray();
        }

        private List<Point2d> ReadEquivalentBoundarySites(BSplineSurface surface, Bounds2d domain, Point2d site, Point3d node)
        {
            var points = new List<Point2d> { site };
            var margin = 1e-9 * (1 + domain.MaximumLength);
            var reach = 10 * Tolerance;
            Read(domain.Min);
            Read(domain.Max);
            Read(new(domain.U.Min, domain.V.Max));
            Read(new(domain.U.Max, domain.V.Min));

            // An interior point of a closed edge can also have an opposite seam representative.
            var active = surface.ActiveSurfaceBounds;
            if (reach < double.PositiveInfinity && (Math.Abs(site.X - active.U.Min) <= margin || Math.Abs(site.X - active.U.Max) <= margin ||
                Math.Abs(site.Y - active.V.Min) <= margin || Math.Abs(site.Y - active.V.Max) <= margin))
            {
                try
                {
                    foreach (var opposite in surface.FindSeam(site, reach).OppositeParameters)
                        if (domain.Contains(opposite))
                            Read(opposite);
                }
                catch (ArithmeticException)
                {
                    // The candidate corners still carry independently checked witnesses.
                }
            }
            return points;

            void Read(Point2d candidate)
            {
                if (points.Any(known => known.DistanceTo(candidate) < margin))
                    return;
                try
                {
                    if (surface.Evaluate(candidate.X, candidate.Y).OffsetFrom(node).Length < reach)
                        points.Add(candidate);
                }
                catch (ArithmeticException)
                {
                    // A corner without a finite evaluation supplies no candidate.
                }
            }
        }

        private bool CanCloseInChart(ContactStation current, ContactStation start)
        {
            Span<double> predicted = stackalloc double[4];
            if (!TryDropDirection(current, start.Point.OffsetFrom(current.Point), predicted))
                predicted.Clear();
            return Allow(0, predicted) && Allow(2, predicted);

            bool Allow(int axis, ReadOnlySpan<double> rates)
            {
                var u = Range(axis).Length;
                var v = Range(axis + 1).Length;
                var actualU = (Coordinate(start.Site, axis) - Coordinate(current.Site, axis)) / u;
                var actualV = (Coordinate(start.Site, axis + 1) - Coordinate(current.Site, axis + 1)) / v;
                var localMove = double.Hypot(rates[axis] / u, rates[axis + 1] / v);
                // The final correction is local in each chart. Opposite UV copies of a seam
                // are far apart in the chart even when they lift to exactly the same point.
                return double.Hypot(actualU, actualV) <= 4 * localMove + 1e-9;
            }
        }

        private readonly record struct ContactNodeChart(ContactStation Station, Vector3d[] Directions);
    }
}
