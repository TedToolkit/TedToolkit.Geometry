// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained boundaries and common mates of the End/Join/RunsOut
// rollover in blend/fillet_executive/session/{insertion,original_trim,finish}.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record NativeCuspSewBoundary(BrepEdge Edge, ICurve3d First, ICurve3d Second);

    internal sealed record NativeCuspSewGeometry(BrepFace Cliff, BrepFace Round, BrepFace Transition,
        BrepVertex FarRoof, BrepVertex FarBoss, BrepVertex JoinRoof, BrepVertex JoinBoss,
        NativeCuspSewBoundary RoofRim, NativeCuspSewBoundary BossRuling, NativeCuspSewBoundary JoinRim,
        NativeCuspSewBoundary RoofRail, NativeCuspSewBoundary BossRail, NativeCuspSewBoundary FarSection,
        NativeCuspSewBoundary JoinSection, NativeCuspSewBoundary TransitionBoss, NativeCuspSewBoundary TransitionLead)
    {
        internal NativeCuspLeadSewChart? PublishedLead { get; init; }
        internal (BrepEdgeId Edge, NativeCuspSewBoundary Boundary)? OuterLeadRail { get; init; }
    }

    // The cut side of each pair was already selected and its two trims use the
    // same intrinsic spatial clock. This assembles those mates after original
    // selection, including the coplanar cap weld in BooleanPostProcess(true).
    internal static bool TryPublishNativeCuspRollover(Brep lead, Brep.MixedCuspRolloverPlan plan,
        NativeCuspRegularRound regular, NativeCuspSewGeometry geometry, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] added)
    {
        result = null;
        added = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (plan.CliffEnds is not [var far] || plan.EndFace != regular.Boss ||
            geometry.Cliff.Plane is not { } cliffPlane || lead.GetFace(regular.Cliff).Plane is not { } heldPlane ||
            cliffPlane.Origin != heldPlane.Origin || cliffPlane.AxisU != heldPlane.AxisU || cliffPlane.AxisV != heldPlane.AxisV ||
            new[] { regular.Roof, regular.Boss, regular.Cliff, plan.ConvexRoundFace }.Distinct().Count() != 4 ||
            new[] { regular.RoofRim, regular.BossRuling, regular.JoinRim, plan.Remnant, plan.ConvexEndArc }.Distinct().Count() != 5 ||
            !TryOtherVertex(plan.ConvexEndArc, plan.Joint, out var runOut) || runOut == far ||
            !TryOtherVertex(plan.Remnant, far, out var joint) || joint != plan.Joint ||
            !Borders(regular.RoofRim, regular.Roof, regular.Cliff) || !Borders(regular.BossRuling, regular.Boss, regular.Cliff) ||
            !Borders(regular.JoinRim, regular.Roof, plan.ConvexRoundFace) || !Borders(plan.Remnant, regular.Roof, regular.Boss) ||
            !Borders(plan.ConvexEndArc, regular.Boss, plan.ConvexRoundFace))
            return false;

        var vertices = new List<BrepVertex>(lead.Vertices.Length + 2);
        var vertexMap = new BrepVertexId?[lead.Vertices.Length];
        for (var i = 0; i < lead.Vertices.Length; i++)
        {
            var id = new BrepVertexId(i);
            var value = lead.GetVertex(id);
            if (id == far || id == joint)
            {
                if (value.MassAttribute is not null)
                    return false;
                continue;
            }
            if (id == runOut)
                value = value with { Tolerance = Math.Max(value.Tolerance,
                    Math.Max(geometry.TransitionBoss.Edge.Tolerance, geometry.TransitionLead.Edge.Tolerance)) };
            vertexMap[i] = AppendVertex(value);
        }
        var farBoss = AppendVertex(geometry.FarBoss);
        var farRoof = AppendVertex(geometry.FarRoof);
        var joinRoof = AppendVertex(geometry.JoinRoof);
        var joinBoss = AppendVertex(geometry.JoinBoss);
        var tail = vertexMap[runOut.Index]!.Value;

        var edges = new List<BrepEdge>(lead.Edges.Length + 4);
        var edgeMap = new BrepEdgeId?[lead.Edges.Length];
        for (var i = 0; i < lead.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var original = lead.GetEdge(id);
            if (id == plan.Remnant || id == plan.ConvexEndArc)
            {
                if (original.MassAttribute is not null)
                    return false;
                continue;
            }
            var edited = original;
            if (id == regular.RoofRim)
                continue;
            if (id == regular.BossRuling)
            {
                if (!ReplaceEndpoint(original, far, farBoss, geometry.BossRuling.Edge, out edited))
                    return false;
            }
            else if (id == regular.JoinRim)
            {
                if (!ReplaceEndpoint(original, joint, joinRoof, geometry.JoinRim.Edge, out edited))
                    return false;
            }
            else if (geometry.OuterLeadRail is { } lower && lower.Edge == id && original.StartVertex is { } first &&
                original.EndVertex is { } last && vertexMap[first.Index] is { } lowStart && vertexMap[last.Index] is { } lowEnd)
                edited = lower.Boundary.Edge with { StartVertex = lowStart, EndVertex = lowEnd };
            else if (original.StartVertex is { } a && original.EndVertex is { } b &&
                vertexMap[a.Index] is { } start && vertexMap[b.Index] is { } end)
                edited = original with { StartVertex = start, EndVertex = end };
            else
                return false;
            edgeMap[i] = new(edges.Count);
            edges.Add(edited);
        }

        // The retained roof-rim split and the transition rails enter the target
        // before the intermediate faces contribute the regular boundary.
        if (!ReplaceEndpoint(lead.GetEdge(regular.RoofRim), far, farRoof, geometry.RoofRim.Edge, out var roofRim))
            return false;
        edgeMap[regular.RoofRim.Index] = new(edges.Count);
        edges.Add(roofRim);
        var bossSkin = AppendEdge(geometry.TransitionBoss, joinBoss, tail);
        var leadSkin = AppendEdge(geometry.TransitionLead, joinRoof, tail);
        var roofRail = AppendEdge(geometry.RoofRail, farRoof, joinRoof);
        var bossRail = AppendEdge(geometry.BossRail, farBoss, joinBoss);
        var farCut = AppendEdge(geometry.FarSection, farBoss, farRoof);
        var join = AppendEdge(geometry.JoinSection, joinRoof, joinBoss);

        var loops = new List<BrepLoop>(lead.Loops.Length + 2);
        var faces = new List<BrepFace>(lead.Faces.Length + 2);
        var faceMap = new BrepFaceId[lead.Faces.Length];
        // The split descendants of roof and earlier round follow the untouched
        // faces in target order, before the two surviving intermediate faces.
        var retainedFaces = Enumerable.Range(0, lead.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => id != regular.Roof && id != plan.ConvexRoundFace)
            .Append(regular.Roof).Append(plan.ConvexRoundFace);
        foreach (var id in retainedFaces)
        {
            var original = lead.GetFace(id);
            var rewritten = new BrepLoopId[original.Loops.Length];
            for (var slot = 0; slot < original.Loops.Length; slot++)
            {
                if (!TryRewrite(id, lead.GetLoop(original.Loops[slot]), out var loop))
                    return false;
                rewritten[slot] = AppendLoop(loop);
            }
            faceMap[id.Index] = new(faces.Count);
            var carrier = id == regular.Cliff ? geometry.Cliff : id == plan.ConvexRoundFace && geometry.PublishedLead is { } published
                ? published.Face : original;
            faces.Add(carrier.WithLoops(rewritten));
        }

        var roundLoop = AppendLoop(new BrepLoop([
            Use(roofRail, false, geometry.RoofRail.First), Use(join, false, geometry.JoinSection.First),
            Use(bossRail, true, geometry.BossRail.First), Use(farCut, false, geometry.FarSection.First),
        ]));
        var transitionLoop = AppendLoop(new BrepLoop([
            Use(bossSkin, true, geometry.TransitionBoss.First), Use(join, true, geometry.JoinSection.Second),
            Use(leadSkin, false, geometry.TransitionLead.First),
        ]));
        var round = new BrepFaceId(faces.Count);
        var transition = new BrepFaceId(faces.Count + 1);
        var shells = new BrepShell[lead.Shells.Length];
        bool? roundMaterial = null;
        bool? transitionMaterial = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = lead.Shells[i];
            if (!shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return false;
            var mapped = Array.ConvertAll(shell.Faces.ToArray(), use => use with { Face = faceMap[use.Face.Index] });
            var roof = FindSide(regular.Roof);
            var boss = FindSide(regular.Boss);
            var cliff = FindSide(regular.Cliff);
            var firstRound = FindSide(plan.ConvexRoundFace);
            var count = new[] { roof, boss, cliff, firstRound }.Count(side => side.HasValue);
            if (count == 0)
            {
                shells[i] = new(shell.Region, mapped);
                continue;
            }
            if (count != 4 || roof is not { } roofSide || boss is not { } bossSide ||
                cliff is not { } cliffSide || firstRound is not { } leadSide)
                return false;
            var r = !Direction(roofSide, roofRail);
            var t = Direction(bossSide, bossSkin);
            if (Direction(bossSide, bossRail) != r || Direction(cliffSide, farCut) == r ||
                Direction(leadSide, leadSkin) == t || t != r)
                return false;
            if (!lead.GetRegion(shell.Region).IsVoid)
                (roundMaterial, transitionMaterial) = (r, t);
            shells[i] = new(shell.Region, [.. mapped, new(round, r), new(transition, t)]);

            BrepFaceUse? FindSide(BrepFaceId face) => mapped.Where(use => use.Face == faceMap[face.Index]).ToArray() is [var side]
                ? side : null;
        }
        if (roundMaterial is not { } roundOrientation || transitionMaterial is not { } transitionOrientation)
            return false;
        faces.Add(geometry.Round.WithLoops([roundLoop], roundOrientation));
        faces.Add(geometry.Transition.WithLoops([transitionLoop], transitionOrientation));

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < edgeMap.Length; i++)
        {
            if (edgeMap[i] is not { } id || lead.GetAuthoredRadialUses(i) is not { } original)
                continue;
            var mapped = new BrepEdgeUseReference[original.Length];
            for (var j = 0; j < mapped.Length; j++)
            {
                var use = original[j];
                var face = faceMap[use.Face.Index];
                var loop = loops[faces[face.Index].Loops[use.LoopIndex].Index];
                var earlier = lead.GetLoop(lead.GetFace(use.Face).Loops[use.LoopIndex]);
                var occurrence = 0;
                for (var k = 0; k < use.TrimIndex; k++)
                    if (earlier.GetTrim(k).Edge?.Index == i)
                        occurrence++;
                var trim = 0;
                for (; trim < loop.TrimCount; trim++)
                    if (loop.GetTrim(trim).Edge == id && occurrence-- == 0)
                        break;
                if (trim == loop.TrimCount)
                    return false;
                mapped[j] = use with { Face = face, TrimIndex = trim };
            }
            radial[id.Index] = mapped;
        }

        var made = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            lead.Regions.ToArray(), radial, tolerance: lead.Tolerance).ReanchorAuthoredRadialUses(cancellationToken);
        if (!made.IsManifoldSolid || !made.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !made.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        result = made;
        added = [faceMap[regular.Cliff.Index], faceMap[regular.Boss.Index], round, transition];
        return true;

        bool TryOtherVertex(BrepEdgeId edge, BrepVertexId at, out BrepVertexId other)
        {
            var row = lead.GetEdge(edge);
            var found = row.StartVertex == at ? row.EndVertex : row.EndVertex == at ? row.StartVertex : null;
            other = found.GetValueOrDefault();
            return found.HasValue && other != at;
        }

        bool Borders(BrepEdgeId edge, BrepFaceId a, BrepFaceId b) => lead.GetRadialEdgeUses(edge) is [var one, var two] &&
            (one.Face == a && two.Face == b || one.Face == b && two.Face == a);

        BrepVertexId AppendVertex(BrepVertex vertex)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(vertex);
            return id;
        }

        bool ReplaceEndpoint(BrepEdge original, BrepVertexId source, BrepVertexId target, BrepEdge support, out BrepEdge edited)
        {
            edited = default;
            var old = original.StartVertex == source ? original.EndVertex : original.EndVertex == source ? original.StartVertex : null;
            if (old is not { } id || vertexMap[id.Index] is not { } survivor || original.MassAttribute is not null)
                return false;
            edited = original.StartVertex == source
                ? support with { StartVertex = target, EndVertex = survivor }
                : support with { StartVertex = survivor, EndVertex = target };
            return true;
        }

        BrepEdgeId AppendEdge(NativeCuspSewBoundary boundary, BrepVertexId start, BrepVertexId end)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(boundary.Edge with { StartVertex = start, EndVertex = end });
            return id;
        }

        BrepLoopId AppendLoop(BrepLoop loop)
        {
            var id = new BrepLoopId(loops.Count);
            loops.Add(loop);
            return id;
        }

        static BrepTrim Use(BrepEdgeId edge, bool reversed, ICurve3d trim) => new(edge, null, reversed, trim);

        bool Direction(BrepFaceUse side, BrepEdgeId edge)
        {
            foreach (var loop in faces[side.Face.Index].Loops)
                foreach (var use in loops[loop.Index].Edges)
                    if (use.Edge == edge)
                        return side.IsReversed ^ use.IsReversed;
            throw new InvalidOperationException("A sewn boundary is missing its paired occurrence.");
        }

        bool TryRewrite(BrepFaceId face, BrepLoop loop, [NotNullWhen(true)] out BrepLoop? updated)
        {
            updated = null;
            var count = loop.TrimCount;
            var trims = new List<BrepTrim>(count + 1);
            var first = 0;
            if (face == regular.Boss)
            {
                // The two concave guide pieces are consecutive in the loop,
                // including when their join crosses the loop's stored start.
                if (count > 1 && IsGuide(loop.GetTrim(0).Edge) && IsGuide(loop.GetTrim(count - 1).Edge))
                    first = count - 1;
            }
            for (var i = 0; i < count; i++)
            {
                var use = loop.GetTrim((first + i) % count);
                if (use.Edge is not { } old)
                {
                    if (use.SingularVertex is not { } singular || vertexMap[singular.Index] is not { } mapped)
                        return false;
                    trims.Add(use with { SingularVertex = mapped });
                    continue;
                }
                if (IsGuide(old))
                {
                    var at = Endpoints(old, use.IsReversed);
                    if (face == regular.Roof && old == plan.Remnant)
                        trims.Add(Use(roofRail, at.Start != far, geometry.RoofRail.Second));
                    else if (face == plan.ConvexRoundFace && old == plan.ConvexEndArc)
                        trims.Add(Use(leadSkin, at.Start != joint, geometry.TransitionLead.Second));
                    else if (face == regular.Boss && i + 1 < count &&
                        loop.GetTrim((first + i + 1) % count) is { Edge: { } next } nextUse &&
                        next != old && IsGuide(next) && at.End == joint && Endpoints(next, nextUse.IsReversed).Start == joint)
                    {
                        if (at.Start == far)
                        {
                            trims.Add(Use(bossRail, false, geometry.BossRail.Second));
                            trims.Add(Use(bossSkin, false, geometry.TransitionBoss.Second));
                        }
                        else if (at.Start == runOut)
                        {
                            trims.Add(Use(bossSkin, true, geometry.TransitionBoss.Second));
                            trims.Add(Use(bossRail, true, geometry.BossRail.Second));
                        }
                        else
                            return false;
                        i++;
                    }
                    else
                        return false;
                    continue;
                }
                if (edgeMap[old.Index] is not { } edge)
                    return false;
                var curve = old == regular.RoofRim ? (face == regular.Roof ? geometry.RoofRim.First : geometry.RoofRim.Second) :
                    old == regular.BossRuling ? (face == regular.Boss ? geometry.BossRuling.First : geometry.BossRuling.Second) :
                    old == regular.JoinRim ? (face == regular.Roof ? geometry.JoinRim.First : geometry.JoinRim.Second) :
                    geometry.OuterLeadRail is { } lower && lower.Edge == old
                        ? (face == plan.ConvexRoundFace ? lower.Boundary.First : lower.Boundary.Second) : use.ParameterCurve;
                if (face == plan.ConvexRoundFace && geometry.PublishedLead is { } published)
                {
                    if (BrepCurveGeometry.ReadExactAffineSpline(curve, edges[edge.Index].Interval) is not { } form)
                        return false;
                    curve = published.Map(form);
                }
                trims.Add(use with { Edge = edge, ParameterCurve = curve });
                if (face == regular.Cliff && (old == regular.RoofRim || old == regular.BossRuling) &&
                    Endpoints(old, use.IsReversed).End == far)
                    trims.Add(Use(farCut, old == regular.RoofRim, geometry.FarSection.Second));
            }
            var vertex = loop.Vertex is { } point ? vertexMap[point.Index] : null;
            if (loop.Vertex.HasValue && !vertex.HasValue)
                return false;
            updated = new(trims.ToArray(), vertex);
            return true;
        }

        bool IsGuide(BrepEdgeId? edge) => edge == plan.Remnant || edge == plan.ConvexEndArc;

        (BrepVertexId? Start, BrepVertexId? End) Endpoints(BrepEdgeId edge, bool reversed)
        {
            var row = lead.GetEdge(edge);
            return reversed ? (row.EndVertex, row.StartVertex) : (row.StartVertex, row.EndVertex);
        }
    }
}
