// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the boundary recut in topology/brep/seam_turn.rs for cutouts reaching a cylinder rim.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct CylinderSeamTrim(BrepTrim Trim, BrepVertexId Start, BrepVertexId End,
        Point2d StartUv, Point2d EndUv);

    private Brep? MoveBandSeamAcrossRimCutouts(BrepFaceId wall, Frame3d frame, BSplineSurface chart,
        BSplineSurface turned, bool swapped, double parameter, CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        var bounds = chart.ActiveSurfaceBounds;
        var angularSlack = FaceUvRegion.ReadResolution(bounds);
        var oldSeams = new HashSet<BrepEdgeId>();
        var oldBreaks = new HashSet<BrepVertexId>();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var vertices = _vertices.ToList();
        var plane = new Plane3d(swapped ? new(0, parameter, 0) : new(parameter, 0, 0), swapped ? new(0, 1, 0) : new(1, 0, 0));
        foreach (var loop in face.Loops)
        {
            if (!ReadBandHoleTrims(GetLoop(loop), swapped, out var trims, out var angular) ||
                !bounds.U.Contains(angular.Min, angularSlack) || !bounds.U.Contains(angular.Max, angularSlack))
                return null;
            foreach (var trim in trims)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = trim.Edge!.Value;
                var edge = GetEdge(id);
                var radial = GetRadialEdgeUses(id);
                if (edge.StartVertex is not { } first || edge.EndVertex is not { } last || radial.Length != 2)
                    return null;
                if (radial[0].Face == wall && radial[1].Face == wall)
                {
                    if (edge.MassAttribute.HasValue || edge.CurveLabel is not null)
                        return null;
                    oldSeams.Add(id);
                    oldBreaks.Add(first);
                    oldBreaks.Add(last);
                    continue;
                }
                var curve = (BSplineCurve)trim.ParameterCurve;
                var span = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                foreach (var hit in curve.IntersectPlane(plane, coplanarTolerance: angularSlack))
                {
                    var fraction = (hit.Parameters.Min - span.Min) / span.Length;
                    if (hit.IsRange)
                    {
                        if (fraction > 1e-11 || span.Max - hit.Parameters.Max > span.Length * 1e-11)
                            return null;
                        continue;
                    }
                    if (fraction <= 1e-11 || fraction >= 1 - 1e-11)
                        continue;
                    var at = edge.Interval.Evaluate(fraction);
                    var expected = chart.Evaluate(parameter, ReadUv(hit.Point).Y);
                    var edgeZone = Math.Max(Tolerance, edge.Tolerance);
                    if (edge.Curve is BSplineCurve spatial)
                        at = SnapCylinderSeamParameter(spatial, edge.Interval, at, expected, edgeZone);
                    var point = edge.Curve.Evaluate(at);
                    var gap = point.OffsetFrom(expected).Length;
                    if (gap > edgeZone)
                        return null;
                    if (!cuts.TryGetValue(id, out var sites))
                        cuts.Add(id, sites = []);
                    if (sites.Any(site => Math.Abs(site.Parameter - at) <= 1e-11 * edge.Interval.Length))
                        continue;
                    sites.Add((at, new(vertices.Count)));
                    vertices.Add(new(point) { Tolerance = Math.Max(edge.Tolerance, gap) });
                }
            }
        }
        foreach (var sites in cuts.Values)
            sites.Sort(static (first, second) => first.Parameter.CompareTo(second.Parameter));
        var (split, pieces) = ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true);
        if (pieces.Count != 0)
            split = split.MatchSewnTrimIntervals(pieces.Values.SelectMany(children => children).ToHashSet(),
                cancellationToken, makePortable: true);

        var target = turned.ActiveSurfaceBounds;
        var oriented = new List<CylinderSeamTrim>();
        var contacts = new Dictionary<BrepVertexId, double>();
        foreach (var loop in face.Loops)
        {
            if (!ReadBandHoleTrims(split.GetLoop(loop), swapped, out var trims, out _))
                return null;
            foreach (var trim in trims)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (oldSeams.Contains(trim.Edge!.Value))
                    continue;
                var curve = (BSplineCurve)trim.ParameterCurve;
                var first = ReadUv(curve.Evaluate(curve.DomainStart));
                var last = ReadUv(curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left));
                var middle = ReadUv(curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5)));
                if (split.StartOfBandTrim(trim) is not { } start || split.EndOfBandTrim(trim) is not { } end ||
                    !RecordContact(start, trim.IsReversed ? last : first) || !RecordContact(end, trim.IsReversed ? first : last))
                    return null;

                var lower = middle.X < parameter;
                if (Math.Abs(middle.X - parameter) <= angularSlack &&
                    curve.ControlPoints.ToArray().All(point => Math.Abs(ReadUv(point).X - parameter) <= angularSlack))
                    lower = (last.Y > first.Y) != (trim.IsReversed ^ swapped);
                var shift = lower ? bounds.Width : 0;
                if (curve.ControlPoints.ToArray().Any(point => !target.U.Contains(ReadUv(point).X + shift, angularSlack)))
                    return null;
                first = first with { X = first.X + shift };
                last = last with { X = last.X + shift };
                oriented.Add(new(ShiftHoleTrim(trim, swapped, shift), start, end,
                    trim.IsReversed ? last : first, trim.IsReversed ? first : last));
            }
        }

        var edges = split._edges.ToList();
        var stations = contacts.OrderBy(contact => contact.Value).ToArray();
        var outerSeed = -1;
        for (var i = 1; i < stations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (low, a) = stations[i - 1];
            var (high, b) = stations[i];
            if (!(b - a > angularSlack))
                return null;
            var midpoint = WriteUv(parameter, double.Lerp(a, b, .5));
            if (ClassifyFaceUv(wall, new(midpoint.X, midpoint.Y), Tolerance).Location != BrepFacePointLocation.Interior)
                continue;
            var range = new ParameterInterval(a, b);
            var curve = turned.CreateIsoCurveAtU(target.U.Min, range);
            var gap = Math.Max(curve.Evaluate(a).OffsetFrom(vertices[low.Index].Point).Length,
                curve.Evaluate(b, SplineKnotSide.Left).OffsetFrom(vertices[high.Index].Point).Length);
            if (gap > Tolerance)
                return null;
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, range, low, high) { Tolerance = gap });
            if (Math.Abs(b - target.V.Max) <= angularSlack)
                outerSeed = oriented.Count;
            AddSeam(target.U.Max, reverse: swapped);
            AddSeam(target.U.Min, reverse: !swapped);

            void AddSeam(double u, bool reverse)
            {
                var uv = new LineSegment3d(WriteUv(u, a), WriteUv(u, b)).ToBSplineCurve().Reparameterize(range);
                oriented.Add(new(new(id, null, reverse, uv), reverse ? high : low, reverse ? low : high,
                    new(u, reverse ? b : a), new(u, reverse ? a : b)));
            }
        }
        if (outerSeed < 0 || ReadCylinderSeamLoops(oriented, outerSeed, angularSlack, cancellationToken) is not { } rebuilt)
            return null;
        var loops = split._loops.ToList();
        var loopIds = new BrepLoopId[rebuilt.Count];
        for (var i = 0; i < rebuilt.Count; i++)
        {
            loopIds[i] = new(loops.Count);
            loops.Add(rebuilt[i]);
        }
        var faces = split._faces.ToArray();
        if (PlaceTurnedBandFace(face, frame, chart, turned, swapped, parameter, loopIds) is not { } placed)
            return null;
        faces[wall.Index] = placed;
        var radialOrder = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < split._edges.Length; i++)
            if (split.GetAuthoredRadialUses(i) is { } uses && !uses.Any(use => use.Face == wall))
                radialOrder[i] = uses;
        var staged = new Brep(split._vertices, [.. edges], [.. loops], faces, split._shells, split._regions,
            radialOrder, tolerance: Tolerance);
        var compact = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Length).ToArray(),
            out _, out var map, keepRadialOrder: true);
        var result = CleanBandSeamBreaks(compact, [.. oldBreaks], map, cancellationToken, joinSharedRim: true);
        if (!result.IsManifoldSolid || result.CheckTopology(cancellationToken).Length != 0)
            return null;
        var rimEdges = result.GetFaceEdgeIds(wall).ToHashSet();
        return result.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken, edgesToMeasure: rimEdges).Body;

        Point2d ReadUv(Point3d uv) => swapped ? new(uv.Y, uv.X) : new(uv.X, uv.Y);
        Point3d WriteUv(double u, double v) => swapped ? new(v, u, 0) : new(u, v, 0);

        bool RecordContact(BrepVertexId vertex, Point2d uv)
        {
            if (Math.Abs(uv.X - parameter) > angularSlack)
                return true;
            if (!bounds.V.Contains(uv.Y, angularSlack))
                return false;
            var station = bounds.V.Clamp(uv.Y);
            return contacts.TryAdd(vertex, station) || Math.Abs(contacts[vertex] - station) <= angularSlack;
        }
    }

    private static List<BrepLoop>? ReadCylinderSeamLoops(List<CylinderSeamTrim> trims, int outerSeed, double resolution,
        CancellationToken cancellationToken)
    {
        var starts = new Dictionary<BrepVertexId, List<int>>();
        for (var i = 0; i < trims.Count; i++)
        {
            if (!starts.TryGetValue(trims[i].Start, out var entries))
                starts.Add(trims[i].Start, entries = []);
            entries.Add(i);
        }
        var used = new bool[trims.Count];
        var loops = new List<BrepLoop>();
        if (!Trace(outerSeed))
            return null;
        for (var i = 0; i < trims.Count; i++)
            if (!used[i] && !Trace(i))
                return null;
        return loops;

        bool Trace(int seed)
        {
            var path = new List<BrepTrim>();
            var current = seed;
            do
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (used[current])
                    return false;
                used[current] = true;
                var last = trims[current];
                path.Add(last.Trim);
                if (!starts.TryGetValue(last.End, out var candidates))
                    return false;
                current = -1;
                foreach (var next in candidates)
                {
                    var first = trims[next].StartUv;
                    if (double.Hypot(first.X - last.EndUv.X, first.Y - last.EndUv.Y) > resolution)
                        continue;
                    if (current >= 0)
                        return false;
                    current = next;
                }
                if (current < 0)
                    return false;
            } while (current != seed);
            loops.Add(new(path.ToArray()));
            return true;
        }
    }
}
