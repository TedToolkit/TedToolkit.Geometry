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
                for (var i = 1; i < stations.Count; i++)
                {
                    var station = stations[i];
                    if (station.Tangent.Dot(stations[i - 1].Tangent) < 0)
                        stations[i] = station with { Tangent = station.Tangent.Scale(-1), Rate = new(-station.Rate.X, -station.Rate.Y) };
                }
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
                    var third = (next - breaks[^1]) / 3;
                    breaks.Add(next);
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
                var missed = false;
                for (var i = 1; i < breaks.Count; i++)
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var span = new ParameterInterval(breaks[i - 1], breaks[i]);
                    if (!FitsSpan(curve, parameters, span, fitTolerance))
                    {
                        missed = true;
                        if (TryFindBetween(stations[i - 1], stations[i], out var station))
                            refined.Add(station);
                    }
                    refined.Add(stations[i]);
                    if (refined.Count > MaximumStations)
                        return false;
                }
                if (refined.Count == stations.Count)
                {
                    if (missed)
                        return false;
                    var (planeParameters, _) = ProjectSectionToPlane(_plane, curve, fitTolerance);
                    section = new(curve, parameters, planeParameters);
                    return true;
                }
                stations = refined;
            }
            return false;
        }

        private bool FitsSpan(BSplineCurve curve, BSplineCurve parameters, ParameterInterval span, double tolerance)
        {
            var fit = true;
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
                var exact = _surface.Evaluate(onPlane.X, onPlane.Y);
                if (curve.Evaluate(t).OffsetFrom(exact).Length > tolerance || !TryMap(uv, out var onSurface) ||
                    _surface.Evaluate(onSurface.X, onSurface.Y).OffsetFrom(exact).Length > tolerance)
                    fit = false;
            }
            return fit;
        }

        // Tracer::between walks the same branch to the middle half of the chord.
        // A poor UV interpolant can put a corrected midpoint on another branch.
        private bool TryFindBetween(Station first, Station last, out Station between)
        {
            between = default;
            var chord = last.Position.OffsetFrom(first.Position);
            var length = chord.Length;
            if (!(length > 0))
                return false;
            var center = first.Position.Along(chord, 0.5);
            var current = first;
            var step = 0.5 * length;
            for (var attempt = 0; attempt < 256; attempt++)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                if (!TryMap(current.Uv, out var uv))
                    return false;
                var (_, u, v) = _surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var speed = u.Scale(current.Rate.X).Add(v.Scale(current.Rate.Y)).Length;
                if (!(speed > 0))
                    return false;
                var next = new Point2d(current.Uv.X + step * current.Rate.X / speed,
                    current.Uv.Y + step * current.Rate.Y / speed);
                if (!TryCorrect(ref next, nearest: false))
                {
                    step *= 0.5;
                    continue;
                }
                if (!TryStation(next, current.Tangent, out var candidate))
                    return false;
                var side = candidate.Position.OffsetFrom(center).Dot(chord) / length;
                if (!double.IsFinite(side))
                    return false;
                var turn = candidate.Tangent.AngleTo(current.Tangent);
                if (!(turn <= _turn) || side > 0.25 * length)
                {
                    step *= 0.5;
                    continue;
                }
                if (side >= -0.25 * length)
                {
                    between = candidate;
                    return true;
                }
                if (turn < 0.25 * _turn)
                    step *= 1.5;
                current = candidate;
            }
            return false;
        }

        private static Point3d Pack(Point2d uv) => new(uv.X, uv.Y, 0);
    }
}
