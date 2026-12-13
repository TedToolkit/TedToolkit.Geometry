// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Rebuilds the cap rail and periodic bore cutout for the first overflow pass.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PlateRoundSplit(BrepEdgeId Head, BrepEdgeId Tail);

    private bool TryAssemblePlateRoundBore(PlateRoundSkin skin, Brep rounded, BrepFaceId skinRound, BrepFaceId cap,
        PlateRoundBore bore, PlateRoundSection section, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var round = skin.Faces[skinRound.Index];
        var selected = skin.Edges[skin.Selection.Index];
        var vertices = _vertices.ToList();
        for (var index = 0; index < skin.Vertices.Length; index++)
        {
            var original = skin.Vertices[index];
            vertices[original.Index] = GetVertex(original) with { Point = rounded.Vertices[index].Point };
        }

        var edges = _edges.ToList();
        var edited = new HashSet<BrepEdgeId>();
        for (var index = 0; index < skin.Edges.Length; index++)
        {
            var id = skin.Edges[index];
            var old = GetEdge(id);
            var moved = rounded.Edges[index];
            if (ReferenceEquals(old.Curve, moved.Curve))
                continue;
            edges[id.Index] = (old with { Curve = moved.Curve, CurveLabel = moved.CurveLabel }).WithNativeCarrier(null);
            edited.Add(id);
        }

        var clock = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
        var rail = edges[selected.Index];
        var rim = edges[bore.Rim.Index];
        var rimDomain = bore.Band.Surface.ActiveSurfaceBounds.U;
        var start = new BrepVertexId(vertices.Count);
        var end = new BrepVertexId(vertices.Count + 1);
        vertices.Add(new(section.Start) { Tolerance = section.Tolerance });
        vertices.Add(new(section.End) { Tolerance = section.Tolerance });
        var railStart = AlongRail(rail, section.Start);
        var railEnd = AlongRail(rail, section.End);
        var rimStart = AlongRim(clock.Min);
        var rimEnd = AlongRim(clock.Max);
        if (!Split(selected, railStart, railEnd, out var railPieces) || !Split(bore.Rim, rimStart, rimEnd, out var rimPieces))
            return false;
        var joint = Add(new(section.Curve, clock, start, end) { Tolerance = section.Tolerance });
        var capHole = GetLoop(bore.CapLoop).GetTrim(0);

        var faces = _faces.ToArray();
        var loops = new List<BrepLoop>(_loops.Length - 1);
        for (var index = 0; index < faces.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            var original = GetFace(id);
            var trimmed = new List<BrepLoopId>(original.Loops.Length);
            var skinFaceIndex = Array.IndexOf(skin.Faces, id);
            for (var local = 0; local < original.Loops.Length; local++)
            {
                var loopId = original.Loops[local];
                if (loopId == bore.CapLoop)
                    continue;
                var old = GetLoop(loopId);
                var current = local == 0 && skinFaceIndex >= 0 ?
                    EditSkinLoop(old, rounded.GetLoop(rounded.Faces[skinFaceIndex].Loops[0]), id) :
                    id == bore.Face ? EditBoreLoop(old) : old;
                trimmed.Add(new(loops.Count));
                loops.Add(current);
            }
            var surface = id == round ? rounded.GetFace(skinRound).WithTolerance(original.Tolerance) : original;
            faces[index] = surface.WithLoops(trimmed.ToArray(), original.FirstSideIsReversed);
        }

        var radials = new BrepEdgeUseReference[]?[edges.Count];
        for (var index = 0; index < _edges.Length; index++)
        {
            if (GetAuthoredRadialUses(index) is not { } uses)
                continue;
            var edge = new BrepEdgeId(index);
            radials[index] = uses.Select(use => PreserveUse(edge, use)).ToArray();
        }
        var staged = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces, _shells, _regions, radials,
            tolerance: Tolerance).ReanchorAuthoredRadialUses(token);
        if (!staged.IsManifoldSolid || staged.GetMaterialCensus() != (1, 0) ||
            !staged.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !staged.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in edited)
        {
            var limit = id == joint ? section.Tolerance : tolerance;
            if (staged.GetRadialEdgeUses(id).Length != 2 || !staged.TryBoundEdgeTrimGap(id, limit, out _, token))
                return false;
        }
        result = staged;
        return true;

        double AlongRim(double t) => rim.Interval.Evaluate(
            (section.BoreTrim.Evaluate(t).X - rimDomain.Min) / rimDomain.Length);

        double AlongRail(BrepEdge edge, Point3d point)
        {
            var origin = vertices[edge.StartVertex!.Value.Index].Point;
            var vector = vertices[edge.EndVertex!.Value.Index].Point.OffsetFrom(origin);
            return edge.Interval.Evaluate(point.OffsetFrom(origin).Dot(vector) / vector.LengthSquared);
        }

        bool Split(BrepEdgeId id, double a, double b, out PlateRoundSplit split)
        {
            split = default;
            var edge = edges[id.Index];
            if (!(edge.Interval.Min < Math.Min(a, b) && Math.Min(a, b) < Math.Max(a, b) &&
                    Math.Max(a, b) < edge.Interval.Max) ||
                edge.Curve.Evaluate(a).OffsetFrom(section.Start).Length > tolerance ||
                edge.Curve.Evaluate(b).OffsetFrom(section.End).Length > tolerance)
                return false;
            var (first, last) = a < b ? (start, end) : (end, start);
            edges[id.Index] = (edge with { Interval = new(edge.Interval.Min, Math.Min(a, b)), EndVertex = first })
                .WithNativeCarrier(null);
            edited.Add(id);
            split = new(id, Add((edge with { Interval = new(Math.Max(a, b), edge.Interval.Max), StartVertex = last })
                .WithNativeCarrier(null)));
            return true;
        }

        BrepEdgeId Add(BrepEdge edge)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(edge);
            edited.Add(id);
            return id;
        }

        BrepLoop EditSkinLoop(BrepLoop original, BrepLoop replacement, BrepFaceId face)
        {
            var trims = new List<BrepTrim>(original.TrimCount + 3);
            for (var index = 0; index < original.TrimCount; index++)
            {
                var old = original.GetTrim(index);
                var next = replacement.GetTrim(index);
                if (old.Edge is not { } id || next.Edge is not { } compact || id != skin.Edges[compact.Index] ||
                    old.IsReversed != next.IsReversed)
                    throw new ArithmeticException("The compact skin changed a retained edge occurrence.");
                next = next with { Edge = id };
                if (id == selected && face == cap)
                {
                    var (railFirst, railLast) = Parts(next, railPieces);
                    // Start the opened hole loop at its cut and keep its original walk through the seam.
                    var (rimLast, rimFirst) = Parts(capHole, rimPieces);
                    if (WalkEnd(railFirst) != WalkStart(rimFirst) || WalkEnd(rimFirst) != WalkStart(rimLast) ||
                        WalkEnd(rimLast) != WalkStart(railLast))
                        throw new ArithmeticException("The retained cap aperture does not meet both tangent rail fragments.");
                    trims.AddRange([railFirst, rimFirst, rimLast, railLast]);
                }
                else if (id == selected && face == round)
                    AddJoint(trims, next, railPieces, section.RoundTrim);
                else
                    trims.Add(face == round || edited.Contains(id) ? next : old);
            }
            return new(trims.ToArray());
        }

        BrepLoop EditBoreLoop(BrepLoop original)
        {
            var trims = new List<BrepTrim>(original.TrimCount + 2);
            for (var i = 0; i < original.TrimCount; i++)
            {
                var trim = original.GetTrim(i);
                if (trim.Edge == bore.Rim)
                    AddJoint(trims, trim, rimPieces, section.BoreTrim);
                else
                    trims.Add(trim);
            }
            return new(trims.ToArray());
        }

        void AddJoint(List<BrepTrim> destination, BrepTrim old, PlateRoundSplit split, BSplineCurve uv)
        {
            var (first, last) = Parts(old, split);
            var (from, to) = (WalkEnd(first), WalkStart(last));
            if (from == start && to == end)
                destination.AddRange([first, new(joint, null, false, uv), last]);
            else if (from == end && to == start)
                destination.AddRange([first, new(joint, null, true, uv), last]);
            else
                throw new ArithmeticException("The shared round and bore section does not close the fragment walk.");
        }

        (BrepTrim First, BrepTrim Last) Parts(BrepTrim trim, PlateRoundSplit split)
        {
            var source = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
            var head = trim with { Edge = split.Head, ParameterCurve = new BoundedUvCurve(source, edges[split.Head.Index].Interval) };
            var tail = trim with { Edge = split.Tail, ParameterCurve = new BoundedUvCurve(source, edges[split.Tail.Index].Interval) };
            return trim.IsReversed ? (tail, head) : (head, tail);
        }

        BrepVertexId? WalkStart(BrepTrim trim) => trim.IsReversed ? edges[trim.Edge!.Value.Index].EndVertex :
            edges[trim.Edge!.Value.Index].StartVertex;

        BrepVertexId? WalkEnd(BrepTrim trim) => trim.IsReversed ? edges[trim.Edge!.Value.Index].StartVertex :
            edges[trim.Edge!.Value.Index].EndVertex;

        BrepEdgeUseReference PreserveUse(BrepEdgeId edge, BrepEdgeUseReference previous)
        {
            BrepEdgeUseReference? found = null;
            var face = faces[previous.Face.Index];
            for (var local = 0; local < face.Loops.Length; local++)
            {
                var loop = loops[face.Loops[local].Index];
                for (var position = 0; position < loop.TrimCount; position++)
                {
                    var trim = loop.GetTrim(position);
                    if (trim.Edge != edge || trim.IsReversed != previous.IsUpper)
                        continue;
                    if (found is not null)
                        throw new ArithmeticException("An authored radial occurrence became ambiguous.");
                    found = new(previous.Face, local, position, previous.IsUpper);
                }
            }
            return found ?? throw new ArithmeticException("An authored radial occurrence was lost.");
        }
    }
}
