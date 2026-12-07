// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail and rib replacement in SolidCore's blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleNodalRound(Brep body, BrepEdgeId selected, BrepEdgeUseReference first,
        BrepEdgeUseReference second, NodalCap startCap, NodalCap endCap, NodalRoundEnds cuts, double tolerance,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var form = cuts.Patch.Surface;
        var (v0, v1) = form.DomainV;
        var start = cuts.Start.FirstTrim.ControlPoints;
        var end = cuts.End.FirstTrim.ControlPoints;
        var alongFirst = new ParameterInterval(start[0].X, end[0].X);
        var alongSecond = new ParameterInterval(start[^1].X, end[^1].X);
        if (!(alongFirst.Length > 0 && alongSecond.Length > 0))
            return false;

        var vertices = body.Vertices.ToArray().ToList();
        var startSecond = new BrepVertexId(vertices.Count);
        var endSecond = new BrepVertexId(vertices.Count + 1);
        vertices[startCap.Vertex.Index] = new(cuts.Start.Curve.ControlPoints[0]);
        vertices[endCap.Vertex.Index] = new(cuts.End.Curve.ControlPoints[0]);
        vertices.Add(new(cuts.Start.Curve.ControlPoints[^1]));
        vertices.Add(new(cuts.End.Curve.ControlPoints[^1]));
        var edges = body.Edges.ToArray().ToList();
        var secondRail = new BrepEdgeId(edges.Count);
        var startRib = new BrepEdgeId(edges.Count + 1);
        var endRib = new BrepEdgeId(edges.Count + 2);
        edges[selected.Index] = MakeEdge(form.CreateIsoCurveAtV(v0, alongFirst), startCap.Vertex, endCap.Vertex);
        edges.Add(MakeEdge(form.CreateIsoCurveAtV(v1, alongSecond), startSecond, endSecond));
        edges.Add(MakeEdge(cuts.Start.Curve, startCap.Vertex, startSecond));
        edges.Add(MakeEdge(cuts.End.Curve, endCap.Vertex, endSecond));
        var edited = new Dictionary<BrepEdgeId, Dictionary<BrepVertexId, BrepVertexId>>();
        var exactTrims = new Dictionary<(BrepEdgeId Edge, BrepFaceId Face), BSplineCurve>();
        Move(startCap.First, startCap.Vertex, startCap.Vertex);
        Move(endCap.First, endCap.Vertex, endCap.Vertex);
        Move(startCap.Second, startCap.Vertex, startSecond);
        Move(endCap.Second, endCap.Vertex, endSecond);
        foreach (var (id, endpoints) in edited)
        {
            var old = body.GetEdge(id);
            if (old.StartVertex is not { } a || old.EndVertex is not { } b)
                return false;
            var from = endpoints.GetValueOrDefault(a, a);
            var to = endpoints.GetValueOrDefault(b, b);
            var startPoint = vertices[from.Index].Point;
            var endPoint = vertices[to.Index].Point;
            if (TryResizeNodalEndIsoEdge(body, id, startPoint, endPoint, tolerance, out var replacement, out var support, out var trim))
                exactTrims.Add((id, support), trim);
            else if (!TryResizeNodalEndEdge(body, id, startPoint, endPoint, tolerance, out replacement))
                return false;
            edges[id.Index] = replacement with { StartVertex = from, EndVertex = to };
        }

        var loops = body.Loops.ToArray().ToList();
        var faces = body.Faces.ToArray().ToList();
        ExtendCap(startCap, cuts.Start);
        ExtendCap(endCap, cuts.End);
        var touched = new HashSet<BrepFaceId> { first.Face, second.Face, startCap.Face, endCap.Face };
        foreach (var face in touched)
            if (!RewriteFace(face))
                return false;

        var roundLoop = new BrepLoopId(loops.Count);
        var roundFace = new BrepFaceId(faces.Count);
        loops.Add(new(new BrepEdgeUse[]
        {
            RailUse(selected, alongFirst, v0, false),
            new(endRib, false, cuts.End.FirstTrim),
            RailUse(secondRail, alongSecond, v1, true),
            new(startRib, true, cuts.Start.FirstTrim),
        }));
        var shells = body.Shells.ToArray();
        var firstFace = body.GetFace(first.Face);
        var firstTrim = body.GetLoop(firstFace.Loops[first.LoopIndex]).GetTrim(first.TrimIndex);
        bool? material = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var uses = shell.Faces.ToArray();
            var attached = uses.Count(use => touched.Contains(use.Face));
            if (attached == 0)
                continue;
            if (attached != touched.Count)
                return false;
            var reversed = !(uses.Single(use => use.Face == first.Face).IsReversed ^ firstTrim.IsReversed);
            if (!body.GetRegion(shell.Region).IsVoid)
            {
                if (material.HasValue)
                    return false;
                material = reversed;
            }
            shells[i] = new(shell.Region, [.. uses, new(roundFace, reversed)], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (material is not { } orientation)
            return false;
        faces.Add(new(form, [roundLoop], orientation, surfaceLabel: cuts.Patch.Definition));
        var candidate = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            body.Regions.ToArray(), tolerance: body.Tolerance);
        return candidate.IsManifoldSolid && candidate.CheckTopology().Length == 0 && TryReconcileRoundVertices(candidate,
            [startCap.Vertex, startSecond, endCap.Vertex, endSecond], tolerance, out rounded);

        void Move(BrepEdgeId id, BrepVertexId vertex, BrepVertexId replacement)
        {
            if (!edited.TryGetValue(id, out var endpoints))
                edited.Add(id, endpoints = []);
            endpoints.Add(vertex, replacement);
        }

        void ExtendCap(NodalCap cap, SetbackTrimTrace cut)
        {
            var face = faces[cap.Face.Index];
            var bounds = face.Surface.ActiveSurfaceBounds;
            foreach (var uv in cut.SecondTrim.ControlPoints)
                bounds = bounds.Include(uv);
            faces[cap.Face.Index] = new(face.Plane!, bounds, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute);
        }

        bool RewriteFace(BrepFaceId id)
        {
            var face = faces[id.Index];
            foreach (var loopId in face.Loops)
            {
                var original = body.GetLoop(loopId);
                var updated = new List<BrepTrim>(original.TrimCount + 2);
                for (var i = 0; i < original.TrimCount; i++)
                {
                    var trim = original.GetTrim(i);
                    if (trim.Edge is not { } edge)
                    {
                        updated.Add(trim);
                        continue;
                    }
                    if (edge == selected || edited.ContainsKey(edge))
                    {
                        var replacement = edge == selected && id == second.Face ? secondRail : edge;
                        ICurve3d uv;
                        if (exactTrims.TryGetValue((edge, id), out var iso))
                            uv = iso;
                        else if (TryMakeRoundRailTrim(face, edges[replacement.Index], trim.ParameterCurve, tolerance, out var fitted))
                            uv = fitted;
                        else
                            return false;
                        trim = trim with { Edge = replacement, ParameterCurve = uv };
                    }
                    updated.Add(trim);
                    var old = body.GetEdge(edge);
                    var vertex = trim.IsReversed ? old.StartVertex : old.EndVertex;
                    if (id == startCap.Face && vertex == startCap.Vertex && (edge == startCap.First || edge == startCap.Second))
                        updated.Add(new(startRib, null, edge == startCap.Second, cuts.Start.SecondTrim));
                    if (id == endCap.Face && vertex == endCap.Vertex && (edge == endCap.First || edge == endCap.Second))
                        updated.Add(new(endRib, null, edge == endCap.Second, cuts.End.SecondTrim));
                }
                loops[loopId.Index] = new(updated.ToArray(), original.Vertex);
            }
            return true;
        }

        static BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);

        static BrepEdgeUse RailUse(BrepEdgeId edge, ParameterInterval along, double v, bool reversed) =>
            new(edge, reversed, new LineSegment3d(new(along.Min, v, 0), new(along.Max, v, 0)).ToBSplineCurve().Reparameterize(along));
    }

    private static bool TryResizeNodalEndIsoEdge(Brep body, BrepEdgeId id, Point3d start, Point3d end, double tolerance,
        out BrepEdge replacement, out BrepFaceId support, [NotNullWhen(true)] out BSplineCurve? trim)
    {
        replacement = default;
        support = default;
        trim = null;
        var edge = body.GetEdge(id);
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            var face = body.GetFace(use.Face);
            if (face.Plane is not null)
                continue;
            var form = face.Surface;
            var original = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (!TryReadOpenIsoTrim(form, original, out var a, out var b))
                return false;
            var alongU = a.X != b.X;
            var iso = alongU ? form.CreateIsoCurveAtV(a.Y) : form.CreateIsoCurveAtU(a.X);
            var first = alongU ? a.X : a.Y;
            var last = alongU ? b.X : b.Y;
            if (!TryReadParameter(start, first, out var lower) || !TryReadParameter(end, last, out var upper) ||
                (upper - lower) * (last - first) <= 0)
                return false;
            var forward = upper > lower;
            var interval = new ParameterInterval(Math.Min(lower, upper), Math.Max(lower, upper));
            if (!(interval.Length > 0))
                return false;
            var span = iso.Extract(interval);
            var uv0 = alongU ? new Point3d(lower, a.Y, 0) : new(a.X, lower, 0);
            var uv1 = alongU ? new Point3d(upper, a.Y, 0) : new(a.X, upper, 0);
            trim = new LineSegment3d(uv0, uv1).ToBSplineCurve().Reparameterize(interval);
            replacement = edge with { Curve = forward ? span : span.Reverse(), Interval = interval };
            support = use.Face;
            return true;

            bool TryReadParameter(Point3d position, double hint, out double parameter)
            {
                parameter = hint;
                var limit = tolerance / 64;
                if (iso.Evaluate(hint).OffsetFrom(position).Length <= limit)
                    return true;
                var solution = iso.DropPoint(position, new(CurvePointQuery.Intersect, limit, hint)).Solution;
                if (solution is not { IsRange: false } accepted)
                    return false;
                parameter = accepted.Parameters.Min;
                return true;
            }
        }
        return false;
    }

    private static bool TryResizeNodalEndEdge(Brep body, BrepEdgeId id, Point3d start, Point3d end, double tolerance,
        out BrepEdge result)
    {
        result = default;
        var old = body.GetEdge(id);
        if (TryContinueConicRimSeam(body, id, start, end, tolerance, out _))
        {
            result = old with { Curve = new LineSegment3d(start, end).ToBSplineCurve(), Interval = new(0, 1), CurveLabel = null };
            return true;
        }

        var circle = (old.CurveLabel ?? old.Curve) switch
        {
            Circle3d c => (Circle3d?)c,
            CircularArc3d a => a.Circle,
            _ => null,
        };
        if (circle is not { } ring)
            return false;
        var angle0 = ReadAngle(old.Curve.Evaluate(old.Interval.Min));
        var angle1 = ReadAngle(old.Curve.Evaluate(old.Interval.Max, SplineKnotSide.Left));
        var middle = old.Curve.EvaluateJet(old.Interval.Evaluate(.5), SplineKnotSide.Right);
        var forward = ring.EvaluateAngularJet(ReadAngle(middle.Position)).FirstDerivative.Dot(middle.FirstDerivative) > 0;
        if (forward && angle1 <= angle0)
            angle1 += Math.Tau;
        else if (!forward && angle1 >= angle0)
            angle1 -= Math.Tau;
        var a0 = Near(ReadAngle(start), angle0);
        var a1 = Near(ReadAngle(end), angle1);
        var sweep = forward ? a1 - a0 : a0 - a1;
        if (!(sweep > 0 && sweep < Math.Tau) || ring.Evaluate(a0).OffsetFrom(start).Length > tolerance ||
            ring.Evaluate(a1).OffsetFrom(end).Length > tolerance)
            return false;
        var form = new CircularArc3d(ring, forward ? a0 : a1, sweep).ToBSplineCurve();
        result = old with { Curve = forward ? form : form.Reverse(), Interval = new(form.DomainStart, form.DomainEnd), CurveLabel = ring };
        return true;

        double ReadAngle(Point3d point)
        {
            var uv = ring.Frame.ToLocal(point);
            return Math.Atan2(uv.Y, uv.X);
        }

        static double Near(double value, double reference) => value + Math.Round((reference - value) / Math.Tau) * Math.Tau;
    }
}
