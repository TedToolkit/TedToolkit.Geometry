// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the four interior strip cuts in solidcore-ops/src/split/tests.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TrySplitClosedInteriorStripLoop(BrepFaceId id, List<BrepFaceSurfaceSection> sections, double tolerance,
        CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var surface = face.Surface;
        var uvTolerance = 8 * FaceUvRegion.ReadResolution(surface.ActiveSurfaceBounds);
        var ends = new InteriorStripEnd[2 * sections.Count];
        try
        {
            for (var i = 0; i < sections.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var section = sections[i];
                var trim = section.FaceParameters;
                if (trim.Degree > 5 || trim.ControlPoints.Length > 256 ||
                    section.Curve is BSplineCurve spatial && spatial.ControlPoints.Length > 512)
                    return null;
                var span = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
                var trace = new CurveOnSurface(surface, trim);
                var intervals = ClassifyFaceCurve(id, trace, tolerance, cancellationToken).Intervals;
                if (intervals.IsEmpty || !CurveGapQueries.TryBoundLiftGapInDomain(section.Curve, trim, surface,
                        surface.ActiveSurfaceBounds, span, tolerance, cancellationToken, out _))
                    return null;
                foreach (var interval in intervals)
                    if (interval.Start.Classification.Location != BrepFacePointLocation.Interior ||
                        interval.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                        interval.End.Classification.Location != BrepFacePointLocation.Interior)
                        return null;
                ends[2 * i] = ReadEnd(span.Min, SplineKnotSide.Right);
                ends[2 * i + 1] = ReadEnd(span.Max, SplineKnotSide.Left);

                InteriorStripEnd ReadEnd(double parameter, SplineKnotSide side)
                {
                    var uv = trace.EvaluateUv(parameter, side);
                    return new(uv, surface.Evaluate(uv.X, uv.Y), section.Curve.Evaluate(parameter, side));
                }
            }

            var mates = new int[ends.Length];
            for (var i = 0; i < ends.Length; i++)
            {
                var found = -1;
                for (var j = 0; j < ends.Length; j++)
                {
                    if (j / 2 == i / 2 || ends[i].Uv.DistanceTo(ends[j].Uv) > uvTolerance ||
                        ends[i].Lift.OffsetFrom(ends[j].Lift).Length > tolerance / 2)
                        continue;
                    if (found >= 0)
                        return null;
                    found = j;
                }
                if (found < 0)
                    return null;
                mates[i] = found;
            }

            var order = new int[sections.Count];
            var visited = new HashSet<int>();
            var next = 0;
            for (var i = 0; i < order.Length; i++)
            {
                if (!visited.Add(next / 2))
                    return null;
                order[i] = next;
                next = mates[next ^ 1];
            }
            if (next != 0 || !IsSimple())
                return null;

            var winding = Array.ConvertAll(order, end => (sections[end / 2].FaceParameters, (end & 1) != 0));
            if (!UvLoopArea.TryEnclose(winding, out var area, cancellationToken) || area.Low <= 0 && area.High >= 0)
                return null;
            if (area.High < 0)
            {
                Array.Reverse(order);
                for (var i = 0; i < order.Length; i++)
                    order[i] ^= 1;
            }

            var vertices = new BrepVertex[_vertices.Length + order.Length];
            _vertices.CopyTo(vertices, 0);
            for (var i = 0; i < order.Length; i++)
            {
                var end = ends[order[i]];
                var mate = ends[mates[order[i]]];
                var radius = Math.Max(ReadGap(end.Lift, end.Guide),
                    Math.Max(ReadGap(end.Lift, mate.Lift), ReadGap(end.Lift, mate.Guide)));
                if (!(radius <= tolerance / 2))
                    return null;
                vertices[_vertices.Length + i] = new(end.Lift) { Tolerance = radius > 0 ? Math.BitIncrement(2 * radius) : 0 };
            }

            var inner = new BrepTrim[order.Length];
            var outer = new BrepTrim[order.Length];
            var cycles = new BrepEdgeUseReference[order.Length][];
            var edges = new BrepEdge[_edges.Length + order.Length];
            _edges.CopyTo(edges, 0);
            var newFace = new BrepFaceId(_faces.Length);
            for (var i = 0; i < order.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var section = sections[order[i] / 2];
                var trim = section.FaceParameters;
                var interval = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
                var reversed = (order[i] & 1) != 0;
                var from = new BrepVertexId(_vertices.Length + i);
                var to = new BrepVertexId(_vertices.Length + (i + 1) % order.Length);
                var edge = new BrepEdgeId(_edges.Length + i);
                edges[edge.Index] = new(section.Curve, interval, reversed ? to : from, reversed ? from : to) { Tolerance = tolerance };
                var held = new BoundedUvCurve(trim, interval);
                var opposite = order.Length - 1 - i;
                inner[i] = new(edge, null, reversed, held);
                outer[opposite] = new(edge, null, !reversed, held);
                cycles[i] = [new(id, 1, opposite, !reversed), new(newFace, 0, i, reversed)];
            }

            BrepLoop[] loops = [.. _loops, new(outer), new(inner)];
            List<BrepLoopId>[] patches = [[face.Loops[0], new(_loops.Length)], [new(_loops.Length + 1)]];
            var draft = new Brep(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            var split = draft.FinishFaceSplitWithRadialCycles(id, edges, loops, patches, static use => use,
                cycles, null, cancellationToken).Body;
            return split.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? split : null;

            bool IsSimple()
            {
                for (var i = 0; i < sections.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var a = sections[i].FaceParameters;
                    var self = a.IntersectSelf(uvTolerance);
                    if (self.Points.Length != 0 || self.LinearOverlaps.Length != 0 || self.CurvedOverlaps.Length != 0)
                        return false;
                    for (var j = i + 1; j < sections.Count; j++)
                    {
                        var b = sections[j].FaceParameters;
                        var intersections = a.IntersectCurve(b, uvTolerance);
                        if (intersections.LinearOverlaps.Length != 0 || intersections.CurvedOverlaps.Length != 0)
                            return false;
                        foreach (var hit in intersections.Points)
                        {
                            var endA = ReadParameterEnd(a, hit.FirstParameter, i);
                            var endB = ReadParameterEnd(b, hit.SecondParameter, j);
                            if (endA < 0 || endB < 0 || mates[endA] != endB)
                                return false;
                        }
                    }
                }
                return true;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        static int ReadParameterEnd(BSplineCurve trim, double parameter, int section)
        {
            var range = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            var roundoff = CertifiedGeometry.Gamma(256) * Math.Max(range.Length, range.MaximumMagnitude);
            return Math.Abs(parameter - range.Min) <= roundoff ? 2 * section :
                Math.Abs(parameter - range.Max) <= roundoff ? 2 * section + 1 : -1;
        }

        static double ReadGap(Point3d first, Point3d second) =>
            (new RoundedVector3d(first) - new RoundedVector3d(second)).Length().High;
    }

    private readonly record struct InteriorStripEnd(Point2d Uv, Point3d Lift, Point3d Guide);
}
