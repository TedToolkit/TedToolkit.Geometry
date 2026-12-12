// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued cliff faces and trim insertion in SolidCore's fillet executive.

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.ExactRoundBuilder;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryPlaceCircularCliffRound(BrepEdgeId guide, CircularCliffRound round, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result, bool restoreWholeSections = false)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var patches = new List<Brep> { round.Sheet };
            var faceJoins = new List<BSplineCurve>(2);
            var collapsedRulings = new List<CircularCliffEnd>(2);
            var mergedRoots = round.Start.Side is null && round.End.Side is null;
            var zone = Math.Max(Tolerance, tolerance);
            var stitches = 8;
            var start = GetVertex(round.Start.Corner).Point;
            var end = GetVertex(round.End.Corner).Point;
            var a = new LineSegment3d(start, round.Start.OnCylinder).ToBSplineCurve();
            var b = new LineSegment3d(round.End.OnCylinder, end).ToBSplineCurve();
            if (!TryBuildEnd(round.Start, a) || !TryBuildEnd(round.End, b.Reverse()))
                return false;

            var wallSurface = GetFace(round.Wall).Surface;
            var wallCuts = new List<FaceCutGuide>(3)
            {
                new(a, new(wallSurface, round.WallTrims[0])),
                new(round.CylinderRail, new(wallSurface, round.WallTrims[1])),
                new(b, new(wallSurface, round.WallTrims[2])),
            };
            if (SplitFaceByTraces(round.Wall, wallCuts, zone, cancellationToken) is not { Regions.Length: 2 } wall ||
                ReadCutterTrace(GetFace(round.Cap), round.CapRail, round.CapRail, zone, cancellationToken) is not { } onCap ||
                wall.Body.SplitFaceByTraces(round.Cap, new List<FaceCutGuide> { new(round.CapRail, onCap) },
                    zone, cancellationToken) is not { Regions.Length: 2 } cap)
                return false;
            var divided = mergedRoots ? cap.Body.PlaceContinuedCliffSupports(round.Start.Root, round.End.Root) : cap.Body;
            var discard = divided.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).Distinct().ToArray();
            if (discard.Length != 2)
                return false;

            var retained = divided.RemoveFaces(discard, cancellationToken);
            var stitch = BrepStitcher.ClosePreparedOpenings([retained, .. patches], zone, preserveSourceData: true);
            if (!IsValidRolloverClosure(stitch, stitches, cancellationToken))
                return false;

            var joined = stitch.Body;
            var roundFace = new BrepFaceId(retained.Faces.Length);
            foreach (var endSite in collapsedRulings)
            {
                if (joined.FitCollapsedCliffTrim(roundFace, endSite, zone, cancellationToken) is not { } fitted)
                    return false;
                joined = fitted;
            }
            joined = joined.MatchSewnTrimIntervals(retained.Faces.Length, cancellationToken, makePortable: true);
            foreach (var baseRail in faceJoins)
            {
                var p = baseRail.Evaluate(baseRail.DomainStart);
                var q = baseRail.Evaluate(baseRail.DomainEnd);
                var candidates = Enumerable.Range(0, joined.Edges.Length).Select(i => new BrepEdgeId(i))
                    .Where(id => HasEnds(joined, id, p, q, tolerance)).ToArray();
                if (candidates.Length != 1 || joined.TryRemoveFaceBoundary(candidates[0], [], [], cancellationToken) is not { } merge)
                    return false;
                joined = merge.Body;
            }
            if (mergedRoots && (!JoinRuling(start) || !JoinRuling(end)))
                return false;
            if (joined.Faces.Length != Faces.Length + (mergedRoots ? 1 : 3) ||
                !ReferenceEquals(joined.GetFace(new(Faces.Length)).Surface, round.Surface) ||
                joined.CheckTopology(cancellationToken).Length != 0)
                return false;
            // Joining the cliff rulings retimes the remaining trims at their common vertices.
            result = mergedRoots ? joined.FitEndpointRoundoff(cancellationToken) : joined;
            return true;

            bool JoinRuling(Point3d corner)
            {
                var vertices = Enumerable.Range(0, joined.Vertices.Length).Select(i => new BrepVertexId(i))
                    .Where(id => joined.GetVertex(id).Point.OffsetFrom(corner).Length <= tolerance).ToArray();
                if (vertices.Length != 1 || joined.NormalizeCliffRuling(vertices[0], tolerance, cancellationToken) is not { } prepared ||
                    prepared.TryJoinAtVertex(vertices[0], [], joinPlanarSplineEdges: false,
                        cancellationToken) is not { } edit)
                    return false;
                joined = edit.Body;
                return true;
            }

            bool TryBuildEnd(CircularCliffEnd site, BSplineCurve upright)
            {
                var corner = GetVertex(site.Corner).Point;
                var root = site.Root;
                var rootBoundary = new List<SurfaceParameterEdgeUse>(4) { CliffUse(upright), TraceUse(root) };
                var foot = site.Side is null ? site.OnCap : site.BaseJunction;
                var rootTolerance = tolerance;
                if (!TryCutOriginalCliffRail(GetEdge(root.BaseEdge), corner, foot, out var baseArc))
                    return false;
                if (site.Side is { } side)
                {
                    if (restoreWholeSections && site.OnRootBoundary.OffsetFrom(foot).Length <= zone)
                    {
                        // The retained section can take the side rail on the original face when its rise is inside the body zone.
                        rootTolerance = zone;
                        collapsedRulings.Add(site);
                        stitches++;
                    }
                    else
                    {
                        var shared = new LineSegment3d(site.OnRootBoundary, foot).ToBSplineCurve();
                        rootBoundary.Add(CliffUse(shared));
                        if (!TryCutOriginalCliffRail(GetEdge(side.BaseEdge), foot, site.OnCap, out var baseLine) ||
                            !TryBuildCliffSheet(side.Support, [CliffUse(shared, reverse: true), TraceUse(side),
                                CliffUse(baseLine, reverse: true)], tolerance, cancellationToken, out var wing,
                                GetFace(side.Face).SurfaceLabel))
                            return false;
                        faceJoins.Add(baseLine);
                        patches.Add(wing);
                        stitches += 3;
                    }
                }
                if (mergedRoots)
                    faceJoins.Add(baseArc);
                rootBoundary.Add(CliffUse(baseArc, reverse: true));
                if (!TryBuildCliffSheet(root.Support, rootBoundary.ToArray(), rootTolerance, cancellationToken, out var extension,
                        GetFace(root.Face).SurfaceLabel))
                    return false;
                patches.Add(extension);
                return true;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static SurfaceParameterEdgeUse TraceUse(CircularCliffSection section) =>
            CliffUse(section.Trace.Curve, section.Trace.SecondParameters);
    }

    private Brep? FitCollapsedCliffTrim(BrepFaceId round, CircularCliffEnd end, double tolerance,
        CancellationToken cancellationToken)
    {
        var face = GetFace(round);
        var trace = end.Side!.Trace.FirstParameters;
        var loop = GetLoop(face.Loops[0]);
        var matches = Enumerable.Range(0, loop.TrimCount).Where(i => loop.GetTrim(i).Edge is { } id &&
            HasEnds(this, id, end.BaseJunction, end.OnCap, tolerance)).ToArray();
        if (matches.Length != 1)
            return null;
        var index = matches[0];
        var trim = loop.GetTrim(index);
        var edge = GetEdge(trim.Edge!.Value);
        var start = edge.Curve.Evaluate(edge.Interval.Min);
        if (start.OffsetFrom(end.OnCap).Length < start.OffsetFrom(end.BaseJunction).Length)
            trace = trace.Reverse();
        trace = trace.Reparameterize(edge.Interval);
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } space ||
            !space.Reparameterize(edge.Interval).TryBoundLiftGap(trace, face.Surface, out var gap, edge.Interval, resolution: tolerance / 8,
                sufficientBound: tolerance, cancellationToken: cancellationToken) || gap > tolerance)
            return null;

        var edges = (BrepEdge[])_edges.Clone();
        edges[trim.Edge.Value.Index] = edge with { Tolerance = Math.Max(edge.Tolerance, gap) };
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        trims[index] = trim with { ParameterCurve = trace };
        var loops = (BrepLoop[])_loops.Clone();
        loops[face.Loops[0].Index] = new(trims);
        return new(_vertices, edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private Brep? NormalizeCliffRuling(BrepVertexId joint, double tolerance, CancellationToken cancellationToken)
    {
        var incident = Enumerable.Range(0, _edges.Length).Where(i => _edges[i].StartVertex == joint || _edges[i].EndVertex == joint)
            .Select(i => new BrepEdgeId(i)).ToArray();
        if (incident.Length != 2)
            return null;
        var edges = (BrepEdge[])_edges.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var range = new ParameterInterval(0, 1);
        foreach (var id in incident)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b || edge.CurveLabel is not null)
                return null;
            var line = new LineSegment3d(GetVertex(a).Point, GetVertex(b).Point);
            if (!CurveProximity.TryProveWithinDistance(edge.Curve, edge.Interval, line, range, tolerance,
                    cancellationToken: cancellationToken))
                return null;
            var spatial = line.ToBSplineCurve();
            // The previous straight round can store a geometrically straight spline with a different rate.
            // Replace both chart lifts together before joining the spatial ruling.
            foreach (var use in GetRadialEdgeUses(id))
            {
                var face = GetFace(use.Face);
                var loopId = face.Loops[use.LoopIndex];
                var loop = loops[loopId.Index];
                var trim = loop.GetTrim(use.TrimIndex);
                var uv = trim.ParameterCurve;
                var trace = new LineSegment3d(uv.Evaluate(uv.DomainStart), uv.Evaluate(uv.DomainEnd, SplineKnotSide.Left)).ToBSplineCurve();
                if (!spatial.TryBoundLiftGap(trace, face.Surface, out var gap, range, resolution: tolerance / 8, sufficientBound: tolerance,
                        cancellationToken: cancellationToken) || gap > tolerance)
                    return null;
                var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                trims[use.TrimIndex] = trim with { ParameterCurve = trace };
                loops[loopId.Index] = new(trims);
            }
            edges[id.Index] = edge with { Curve = line, Interval = range };
        }
        return new(_vertices, edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private Brep PlaceContinuedCliffSupports(CircularCliffSection first, CircularCliffSection last)
    {
        var faces = (BrepFace[])_faces.Clone();
        Place(first);
        Place(last);
        return new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        void Place(CircularCliffSection section)
        {
            var face = GetFace(section.Face);
            faces[section.Face.Index] = new(section.Support, face.Loops.ToArray(), face.FirstSideIsReversed,
                face.MassAttribute, surfaceLabel: face.SurfaceLabel);
        }
    }

    private static bool HasEnds(Brep body, BrepEdgeId id, Point3d a, Point3d b, double tolerance)
    {
        var edge = body.GetEdge(id);
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
            return false;
        var p = body.GetVertex(start).Point;
        var q = body.GetVertex(end).Point;
        return p.OffsetFrom(a).Length <= tolerance && q.OffsetFrom(b).Length <= tolerance ||
            p.OffsetFrom(b).Length <= tolerance && q.OffsetFrom(a).Length <= tolerance;
    }
}
