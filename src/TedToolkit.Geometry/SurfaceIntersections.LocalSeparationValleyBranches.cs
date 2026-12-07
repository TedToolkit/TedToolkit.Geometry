// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts split valleys, meetings and flank sweeps from ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryEmitSplitValley(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            LocalValleyBounds bounds, SplineImplicitSection valley, Vector3d direction, double speed, double resolution,
            double roundoff, CancellationToken cancellationToken)
        {
            var range = valley.SweepInterval;
            var meetings = new List<ValleyPoint>();
            if (!FindMeetings())
                return false;
            var from = range.Min;
            foreach (var site in meetings)
            {
                if (site.Station > from && !Emit(new(from, site.Station)))
                    return false;
                from = site.Station;
            }
            if (from < range.Max && !Emit(new(from, range.Max)))
                return false;
            foreach (var site in meetings)
            {
                if (!site.Inside)
                    continue;
                var uv = UnitSquare.Clamp(site.Parameters.First);
                var st = UnitSquare.Clamp(site.Parameters.Second);
                if (a.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(b.Surface.Evaluate(st.X, st.Y)).Length > tolerance / 8)
                    return false;
                _localJunctions.Add(new(a.ToInput(uv), b.ToInput(st)));
            }
            return true;

            bool Emit(ParameterInterval section) =>
                EmitSide(section, true) && EmitSide(section, false);

            bool EmitSide(ParameterInterval section, bool lower)
            {
                var sideSpeed = speed + 2 * ReadDerivative(a, bounds.AcrossU).Size;
                return TryEmitLocalValleyBranch(a, b, field, section, sideSpeed, resolution, false, Read,
                    (p, q) => bounds.EncloseBranch(p.Parameters.First, q.Parameters.First, p.Minimum, q.Minimum, lower), cancellationToken);

                bool Read(double t, out ValleyPoint point) => ReadSide(t, lower, out point);
            }

            bool FindMeetings()
            {
                if (!ReadStation(range.Min, out var start) || !ReadStation(range.Max, out var end))
                    return false;
                var low = start;
                if (low.Derivative <= roundoff)
                    AddMeeting(low);
                const int stations = 32;
                for (var i = 1; i <= stations; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var t = range.Evaluate((double)i / stations);
                    var high = end;
                    if (i < stations && !ReadStation(t, out high))
                        return false;
                    if (low.Derivative > 0 && high.Derivative <= 0)
                    {
                        var left = low.Point.Station;
                        var right = high.Point.Station;
                        var peak = high;
                        for (var step = 0; step < 60; step++)
                        {
                            var m = double.Lerp(left, right, .5);
                            if (m <= left || m >= right)
                                break;
                            if (!ReadStation(m, out peak))
                                return false;
                            if (peak.Derivative > 0)
                                left = m;
                            else
                                right = m;
                        }
                        AddMeeting(peak);
                    }
                    low = high;
                }
                if (low.Derivative >= -roundoff)
                    AddMeeting(low);
                return true;

                void AddMeeting(SplitValleyStation station)
                {
                    // At a flat maximum, roundoff can shift the zero of the derivative to either side
                    // of a shared cell edge. Prefer that edge if the intervening valley is also flat.
                    if (CanUseEdge(station, start))
                        station = start;
                    else if (CanUseEdge(station, end))
                        station = end;
                    var point = station.Point;
                    if (Math.Abs(station.Distance) <= roundoff &&
                        (meetings.Count == 0 || point.Station - meetings[^1].Station > 1e-12))
                        meetings.Add(point);
                }

                bool CanUseEdge(SplitValleyStation station, SplitValleyStation edge)
                {
                    var delta = Math.Abs(station.Point.Station - edge.Point.Station);
                    if (!(delta > 0 && delta * speed <= 8 * resolution) || Math.Abs(edge.Distance) > roundoff ||
                        Math.Abs(edge.Derivative) > roundoff)
                        return false;
                    return ReadStation(double.Lerp(station.Point.Station, edge.Point.Station, .5), out var middle) &&
                        Math.Abs(middle.Distance) <= roundoff && Math.Abs(middle.Derivative) <= roundoff;
                }
            }

            bool ReadStation(double station, out SplitValleyStation result)
            {
                result = default;
                if (!TryReadLocalValleyStation(a.Surface, b.Surface, field.Series, bounds, valley, direction, station,
                        cancellationToken, out var uv, out var sample))
                    return false;
                var slope = bounds.AcrossU ? sample.Gradient.Y : sample.Gradient.X;
                var point = ReadPoint(uv);
                result = new(new(station, new(uv, sample.Hit.Parameters), point, uv),
                    bounds.Sign * sample.Hit.LineParameter, bounds.Sign * slope);
                return true;
            }

            bool ReadSide(double station, bool lower, out ValleyPoint result)
            {
                result = default;
                foreach (var meeting in meetings)
                    if (station == meeting.Station)
                    {
                        result = meeting;
                        return true;
                    }
                if (!ReadStation(station, out var bottom) || bottom.Distance > roundoff)
                    return false;
                if (bottom.Distance >= 0)
                {
                    result = bottom.Point;
                    return true;
                }
                var minimum = bottom.Point.Parameters.First;
                var from = bounds.AcrossU ? minimum.X : minimum.Y;
                var to = lower ? bounds.Across.Min : bounds.Across.Max;
                var negative = bottom.Distance;
                if (!ReadSidePoint(station, to, minimum, out var outside, out var positive))
                    return false;
                if (positive <= 0)
                {
                    result = outside;
                    return true;
                }
                var threshold = Math.Min(roundoff, Math.Sqrt(-2 * bounds.Minimum * bottom.Distance) * 1e-10);
                for (var step = 0; step < 70; step++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var f = step % 4 == 3 ? .5 : -negative / (positive - negative);
                    var at = double.Lerp(from, to, Math.Clamp(f, .1, .9));
                    if (!ReadSidePoint(station, at, minimum, out var point, out var gap))
                        return false;
                    if (Math.Abs(gap) <= threshold || Math.Abs(to - from) <= 1e-8 && Math.Abs(gap) <= roundoff)
                    {
                        result = point;
                        return true;
                    }
                    if (gap < 0)
                        (from, negative) = (at, gap);
                    else
                        (to, positive) = (at, gap);
                }
                return false;
            }

            bool ReadSidePoint(double station, double across, Point2d minimum, out ValleyPoint result, out double gap)
            {
                result = default;
                gap = 0;
                var uv = bounds.AcrossU ? new Point2d(across, station) : new(station, across);
                var p = ReadPoint(uv);
                if (!TryReadLocalRay(b.Surface, field.Series, direction, uv, p, out var hit))
                    return false;
                gap = bounds.Sign * hit.LineParameter;
                result = new(station, new(uv, hit.Parameters), p, minimum);
                return true;
            }

            Point3d ReadPoint(Point2d uv) =>
                a.Surface.EvaluateContinuedEndSpans(uv.X, uv.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right);
        }

        private readonly record struct SplitValleyStation(ValleyPoint Point, double Distance, double Derivative);
    }
}
