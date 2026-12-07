// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Hermite spans in SolidCore's blend/fillet_geom/surface_plane_curve.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SeededPlaneSection
    {
        private bool TryFit(List<Station> stations, [NotNullWhen(true)] out SurfacePlaneSectionTrace? section)
        {
            section = null;
            var fitTolerance = _tolerance / 10;
            for (var pass = 0; pass < 20; pass++)
            {
                var breaks = new List<double>(stations.Count) { 0 };
                var spatial = new List<Point3d> { stations[0].Position };
                var trim = new List<Point3d> { Pack(stations[0].Uv) };
                for (var i = 1; i < stations.Count; i++)
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var a = stations[i - 1];
                    var b = stations[i];
                    var length = b.Position.OffsetFrom(a.Position).Length;
                    var next = breaks[^1] + length;
                    if (!(next > breaks[^1] && double.IsFinite(next)))
                        return false;
                    breaks.Add(next);
                    var third = length / 3;
                    spatial.Add(a.Position.Along(a.Tangent, third));
                    spatial.Add(b.Position.Along(b.Tangent, -third));
                    spatial.Add(b.Position);
                    trim.Add(Pack(Step(a.Uv, a.Rate, third)));
                    trim.Add(Pack(Step(b.Uv, b.Rate, -third)));
                    trim.Add(Pack(b.Uv));
                }

                var knots = ClampedKnots(breaks, 3);
                var curve = new BSplineCurve(3, spatial.ToArray(), knots);
                var parameters = new BSplineCurve(3, trim.ToArray(), knots);
                var refined = new List<Station>(stations.Count) { stations[0] };
                for (var i = 1; i < breaks.Count; i++)
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var span = new ParameterInterval(breaks[i - 1], breaks[i]);
                    if (!FitsSpan(curve, parameters, span, fitTolerance, out var mid))
                    {
                        if (!mid.HasValue || !TryStation(mid.Value, stations[i - 1].Tangent, out var station))
                            return false;
                        refined.Add(station);
                    }
                    refined.Add(stations[i]);
                    if (refined.Count > MaximumStations)
                        return false;
                }
                if (refined.Count == stations.Count)
                {
                    var (planeParameters, _) = ProjectSectionToPlane(_plane, curve, fitTolerance);
                    section = new(curve, parameters, planeParameters);
                    return true;
                }
                stations = refined;
            }
            return false;
        }

        private bool FitsSpan(BSplineCurve curve, BSplineCurve parameters, ParameterInterval span, double tolerance,
            out Point2d? midpoint)
        {
            var fit = true;
            midpoint = null;
            for (var sample = 1; sample <= 3; sample++)
            {
                var t = span.Evaluate(sample / 4d);
                var point = parameters.Evaluate(t);
                var uv = new Point2d(point.X, point.Y);
                var corrected = uv;
                if (!TryCorrect(ref corrected, nearest: false) || !TryMap(corrected, out var onPlane))
                {
                    fit = false;
                    continue;
                }
                if (sample == 2)
                    midpoint = corrected;
                var exact = _surface.Evaluate(onPlane.X, onPlane.Y);
                if (curve.Evaluate(t).OffsetFrom(exact).Length > tolerance || !TryMap(uv, out var onSurface) ||
                    _surface.Evaluate(onSurface.X, onSurface.Y).OffsetFrom(exact).Length > tolerance)
                    fit = false;
            }
            return fit;
        }

        private static Point3d Pack(Point2d uv) => new(uv.X, uv.Y, 0);
    }
}
