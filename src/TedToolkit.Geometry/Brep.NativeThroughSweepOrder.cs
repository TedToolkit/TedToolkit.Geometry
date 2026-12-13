// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the linear through-sheet cuts in topology/proto_topology/p2.rs and
// topology/brep/p9.rs::make_edge_in_face_with_vu_with_curve_identity.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record NativeThroughSweepOrder(BrepFaceId[] Faces, BrepFaceUse[] ShellMembers, int[] LoopHeads, bool[] ReverseCarriers,
        int PrimaryCount, Vector3d Travel);

    private NativeThroughSweepOrder? ReadNativeThroughSweepOrder(Brep primary, Brep sheet,
        PlanarBooleanImprint first, PlanarBooleanImprint second, Vector3d travel, CancellationToken cancellationToken)
    {
        if (primary.SweepRecordFaceOrder.IsDefaultOrEmpty || primary._shells.Length != 1 || _shells.Length != 1 ||
            _faces.Length != first.Fragments.Count + second.Fragments.Count ||
            _faces.Any(face => face.Loops.Length != 1 || face.FirstSideIsReversed))
            return null;
        if (sheet._faces is not [var profile] || first.EdgeSources is not { } sources ||
            !TryReadBoxSweepPlane(profile.Surface, out var sheetPlane) ||
            !sheetPlane.AxisV.TryNormalizeDirection(out var profileDirection))
            return null;

        var firstCount = first.Fragments.Count;
        var primaryCuts = new Dictionary<BrepFaceId, int>();
        var primarySame = new HashSet<BrepFaceId>();
        var sheetHeads = new Dictionary<BrepFaceId, (int Trim, double Across, double Along)>();
        var reverseCarriers = new bool[_edges.Length];
        for (var ei = 0; ei < sources.Length; ei++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sources[ei] >= 0)
                continue;
            var primaryUses = first.Body.GetRadialEdgeUses(new(ei));
            if (primaryUses.Length != 2)
                return null;
            var firstUse = primaryUses[0];
            var original = first.Fragments[firstUse.Face.Index].Source;
            if (primary.GetFace(original).Plane is not { } plane || ReadTrim(firstUse).Edge is not { } edgeId)
                return null;
            var edge = GetEdge(edgeId);
            var (start, end) = Endpoints(this, edge);
            var alongCarrier = end.OffsetFrom(start);
            var forward = plane.Normal.Cross(sheetPlane.Normal).Dot(alongCarrier) > 0;
            if (!forward && (edge.Curve is not LineSegment3d || edge.Interval != new ParameterInterval(0, 1)))
                return null;
            reverseCarriers[edgeId.Index] = !forward;
            var sameFaces = primaryUses[0].Face == primaryUses[1].Face;
            foreach (var occurrence in primaryUses)
            {
                var placed = ReadTrim(occurrence);
                if (placed.Edge != edgeId || original != first.Fragments[occurrence.Face.Index].Source)
                    return null;
                var same = placed.IsReversed != forward;
                if (same)
                    primarySame.Add(occurrence.Face);
                if ((!sameFaces || same) && !primaryCuts.TryAdd(occurrence.Face, occurrence.TrimIndex))
                    return null;
            }

            var across = start.OffsetFrom(default).Dot(profileDirection) + end.OffsetFrom(default).Dot(profileDirection);
            var along = start.OffsetFrom(default).Dot(travel) + end.OffsetFrom(default).Dot(travel);
            var shared = false;
            foreach (var occurrence in GetRadialEdgeUses(edgeId))
            {
                if (occurrence.Face.Index < firstCount)
                    continue;
                shared = true;
                if (!sheetHeads.TryGetValue(occurrence.Face, out var held) ||
                    across > held.Across || across == held.Across && along > held.Along)
                    sheetHeads[occurrence.Face] = (occurrence.TrimIndex, across, along);
            }
            if (!shared)
                return null;
        }
        if (primaryCuts.Count == 0 || sheetHeads.Count != second.Fragments.Count)
            return null;

        var fragments = Enumerable.Range(0, firstCount).Select(i => new BrepFaceId(i))
            .ToLookup(id => first.Fragments[id.Index].Source);
        var retained = new Dictionary<BrepFaceId, BrepFaceId>();
        var newFaces = new List<BrepFaceId>();
        foreach (var id in primary.SweepRecordFaceOrder)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pieces = fragments[id].ToArray();
            if (pieces is [var only])
            {
                retained.Add(id, only);
                continue;
            }
            if (pieces is not [var a, var b] || primarySame.Contains(a) == primarySame.Contains(b))
                return null;
            var keepFirst = primarySame.Contains(a);
            retained.Add(id, keepFirst ? a : b);
            newFaces.Add(keepFirst ? b : a);
        }
        var sheetFaces = sheetHeads.OrderBy(pair => pair.Value.Across).Select(pair => pair.Key).ToArray();
        var appended = newFaces.Concat(sheetFaces).ToArray();
        var faces = primary.SweepRecordFaceOrder.Select(id => retained[id]).Concat(appended).ToArray();
        var shell = primary._shells[0].Faces.ToArray().Select(side => side with { Face = retained[side.Face] })
            .Concat(appended.SelectMany(id => new BrepFaceUse[] { new(id, false), new(id, true) })).ToArray();

        var heads = new int[_faces.Length];
        foreach (var (original, face) in retained)
        {
            if (primaryCuts.ContainsKey(face))
                continue;
            var old = primary.GetLoop(primary.GetFace(original).Loops[0]).GetTrim(0);
            if (old.Edge is not { } oldId)
                return null;
            var (start, end) = Endpoints(primary, primary.GetEdge(oldId));
            var axis = end.OffsetFrom(start);
            var loop = first.Body.GetLoop(first.Body.GetFace(face).Loops[0]);
            var min = double.PositiveInfinity;
            var anchor = -1;
            for (var ti = 0; ti < loop.TrimCount; ti++)
            {
                if (loop.GetTrim(ti).Edge is not { } next || sources[next.Index] != oldId.Index)
                    continue;
                var (a, b) = Endpoints(first.Body, first.Body.GetEdge(next));
                var clock = Math.Min(a.OffsetFrom(start).Dot(axis), b.OffsetFrom(start).Dot(axis));
                if (clock < min)
                    (anchor, min) = (ti, clock);
            }
            if (anchor < 0)
                return null;
            heads[face.Index] = anchor;
        }
        foreach (var (face, head) in primaryCuts)
            heads[face.Index] = head;
        foreach (var (face, site) in sheetHeads)
            heads[face.Index] = site.Trim;
        return new(faces, shell, heads, reverseCarriers, firstCount, travel);

        BrepTrim ReadTrim(BrepEdgeUseReference use) => GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

        static (Point3d Start, Point3d End) Endpoints(Brep body, BrepEdge edge) =>
            (body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point);
    }

    private Brep PublishNativeThroughSweepOrder(NativeThroughSweepOrder order, BrepEdgeUseReference[]?[] radial,
        NativeSweepRadialStart?[] starts, CancellationToken cancellationToken)
    {
        var edges = (BrepEdge[])_edges.Clone();
        for (var ei = 0; ei < edges.Length; ei++)
        {
            if (!order.ReverseCarriers[ei])
                continue;
            var edge = edges[ei];
            var line = (LineSegment3d)edge.Curve;
            edges[ei] = edge with { Curve = new LineSegment3d(line.End, line.Start), StartVertex = edge.EndVertex, EndVertex = edge.StartVertex };
        }
        var loops = (BrepLoop[])_loops.Clone();
        for (var fi = 0; fi < _faces.Length; fi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var head = order.LoopHeads[fi];
            var loopId = _faces[fi].Loops[0];
            var loop = loops[loopId.Index];
            if (head == 0 && !loop.Edges.ToArray().Any(use => order.ReverseCarriers[use.Edge.Index]))
                continue;
            var trims = new BrepTrim[loop.TrimCount];
            for (var ti = 0; ti < trims.Length; ti++)
            {
                var trim = loop.GetTrim((head + ti) % trims.Length);
                if (trim.Edge is { } id && order.ReverseCarriers[id.Index])
                    trim = trim with { IsReversed = !trim.IsReversed, ParameterCurve = ReverseParameterCurve(trim.ParameterCurve) };
                trims[ti] = trim;
            }
            loops[loopId.Index] = new(trims, loop.Vertex);
        }

        for (var ei = 0; ei < radial.Length; ei++)
        {
            var reverse = order.ReverseCarriers[ei];
            if (radial[ei] is { } cycle)
            {
                if (reverse)
                    Array.Reverse(cycle);
                for (var ui = 0; ui < cycle.Length; ui++)
                    cycle[ui] = MoveUse(cycle[ui], reverse);
            }
            if (starts[ei] is { } start)
                starts[ei] = new(MoveUse(start.Occurrence, reverse), start.CarrierIncreasing ^ reverse, start.CoedgeIncreasing ^ reverse);
        }
        var faces = ReadNativeThroughSweepPlanes(order, edges, loops, cancellationToken);
        return new Brep(_vertices, edges, loops, faces, [new(_shells[0].Region, order.ShellMembers)], _regions, radial,
            tolerance: Tolerance).ReanchorAuthoredRadialUses(cancellationToken)
            .WithSweepRecordOrder(order.Faces, scalePlaneCharts: true).WithNativeSweepRadialStarts(starts);

        BrepEdgeUseReference MoveUse(BrepEdgeUseReference use, bool reverse)
        {
            var size = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).TrimCount;
            return use with { TrimIndex = (use.TrimIndex - order.LoopHeads[use.Face.Index] + size) % size, IsUpper = use.IsUpper ^ reverse };
        }

        static ICurve3d ReverseParameterCurve(ICurve3d curve) => curve switch
        {
            LineSegment3d line => new LineSegment3d(line.End, line.Start),
            BSplineCurve spline => spline.Reverse(),
            _ => new NormalizedCurveSpan(curve, 1, 0),
        };
    }
}
