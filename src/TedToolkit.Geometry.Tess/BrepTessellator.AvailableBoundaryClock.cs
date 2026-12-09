// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored edge parameter in solidcore-tess/src/mesher/mod.rs::boundary.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private Dictionary<(int Vertex, Point2d Original), Point2d>? ReadPublishedBoundaryStations(
            BrepFaceId id, BrepFace face, Bounds2d domain)
        {
            Dictionary<(int Vertex, Point2d Original), Point2d>? published = null;
            foreach (var loopId in face.Loops)
            {
                var loop = body.GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = body.GetLoopTrim(new(id, false), loopId, i);
                    if (trim.Edge is not { } edge || _edges[edge.Index] is not { Fractions: { } fractions, Vertices.Length: > 2 } sampled)
                        continue;
                    var interval = body.GetEdge(edge).Interval;
                    var curve = trim.ParameterCurve;
                    if (curve.DomainStart == interval.Min && curve.DomainEnd == interval.Max || !HasOneOccurrence(id, edge))
                        continue;

                    // CheckFaceBoundary checked both lifts on these same samples. Keep the original UVs for
                    // chart construction, including endpoint joins, and publish the native interior clock only
                    // when both sequences follow the same ordered side. This leaves all mesh geometry intact.
                    var intrinsic = trim with { IsReversed = false };
                    var start = body.EvaluateParameterTrim(intrinsic, fractions[0]);
                    var end = body.EvaluateParameterTrim(intrinsic, fractions[^1]);
                    if (ReadSideStations(intrinsic, interval, sampled, fractions, domain, start, end) is not { } stations)
                        continue;
                    published ??= [];
                    foreach (var station in stations)
                        published.Add((station.Vertex, station.Original), station.Authored);
                }
            }
            return published;
        }

        private bool HasOneOccurrence(BrepFaceId face, BrepEdgeId edge)
        {
            var seen = false;
            foreach (var use in body.GetRadialEdgeUses(edge))
            {
                if (use.Face != face)
                    continue;
                if (seen)
                    return false;
                seen = true;
            }
            return seen;
        }

        private BoundaryClockStation[]? ReadSideStations(BrepTrim trim, ParameterInterval interval, SampledEdge sampled,
            double[] fractions, Bounds2d domain, Point2d start, Point2d end)
        {
            var alongU = start.Y == end.Y && start.X != end.X;
            if ((!alongU && (start.X != end.X || start.Y == end.Y)) || !domain.Contains(start) || !domain.Contains(end))
                return null;

            var first = Along(start);
            var last = Along(end);
            var fixedCoordinate = Across(start);
            var increasing = first < last;
            var previousOriginal = first;
            var previousAuthored = first;
            var result = new BoundaryClockStation[fractions.Length - 2];
            for (var i = 1; i < fractions.Length - 1; i++)
            {
                var original = body.EvaluateParameterTrim(trim, fractions[i]);
                var authored = ReadAuthoredGuideUv(trim.ParameterCurve, interval.Evaluate(fractions[i]));
                if (!Follows(original, ref previousOriginal) || !Follows(authored, ref previousAuthored))
                    return null;
                result[i - 1] = new(sampled.Vertices[i], original, authored);
            }
            return result;

            double Along(Point2d point) => alongU ? point.X : point.Y;
            double Across(Point2d point) => alongU ? point.Y : point.X;

            bool Follows(Point2d point, ref double previous)
            {
                var next = Along(point);
                if (Across(point) != fixedCoordinate || !(increasing ? previous < next && next < last : last < next && next < previous))
                    return false;
                previous = next;
                return true;
            }
        }

        private readonly record struct BoundaryClockStation(int Vertex, Point2d Original, Point2d Authored);
    }
}
