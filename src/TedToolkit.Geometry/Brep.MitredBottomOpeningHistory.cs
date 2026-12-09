// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Tracks the closing-wall role in offset/offset_executive/p1.rs for the mitred bottom opening.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record MitredBottomCavityOrigins(SupportOffsetLineage Origins, BrepFaceId[] StepFaces, BrepEdgeId[] StepSources);

    private MitredBottomCavityOrigins? ReadMitredBottomCavityOrigins(MitredBottomOpeningStock stock, Brep step,
        BrepFaceId stepTop, BrepFaceId stepBottom, Brep upper, BrepFaceId upperBottom, BrepFaceId upperLid,
        Brep cavity, BrepFaceId portal, double wall, double budget, CancellationToken cancellationToken)
    {
        var faces = new int[cavity._faces.Length][];
        var steps = new BrepFaceId[4];
        var rounds = new BrepFaceId[4];
        var sources = new BrepEdgeId[4];
        if (FindMitredRetainedFace(cavity, step.GetFace(stepBottom)) != portal ||
            FindMitredRetainedFace(cavity, upper.GetFace(upperLid)) is not { } roof)
            return null;
        faces[portal.Index] = [stock.Opening.Index];
        faces[roof.Index] = [stock.Lid.Index];
        for (var side = 0; side < 4; side++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadSide(step, stepTop, side) is not { } stepFace ||
                ReadSide(upper, upperBottom, side) is not { } round ||
                upper.GetFace(round).SurfaceLabel is not CylinderFaceLabel label ||
                !(Math.Abs(label.Radius - (stock.Radius - wall)) <= budget) ||
                FindMitredRetainedFace(cavity, step.GetFace(stepFace)) is not { } heldStep ||
                FindMitredRetainedFace(cavity, upper.GetFace(round)) is not { } heldRound)
                return null;
            var flanks = upper.GetFaceEdgeIds(round).Select(edge => upper.MitredBottomOtherFace(edge, round))
                .Where(id => id is { } value && value != upperBottom && upper.GetFace(value).SurfaceLabel is null).ToArray();
            if (flanks is not [BrepFaceId flank] ||
                FindMitredRetainedFace(cavity, upper.GetFace(flank)) is not { } heldFlank ||
                heldStep == heldRound || heldStep == heldFlank || heldRound == heldFlank ||
                faces[heldStep.Index] is not null || faces[heldRound.Index] is not null || faces[heldFlank.Index] is not null)
                return null;
            faces[heldStep.Index] = [];
            faces[heldRound.Index] = [stock.Sides[side].Round.Index];
            faces[heldFlank.Index] = [stock.Sides[side].Wall.Index];
            steps[side] = heldStep;
            rounds[side] = heldRound;
            sources[side] = stock.Sides[side].Rim;
        }
        if (faces.Any(origins => origins is null))
            return null;

        var sourceEdges = new Dictionary<(int, int), int>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var uses = GetRadialEdgeUses(new(i));
            if (uses is not [var a, var b] || a.Face == b.Face ||
                !sourceEdges.TryAdd(Pair(a.Face.Index, b.Face.Index), i))
                return null;
        }

        var edges = new int[cavity._edges.Length][];
        var generatedCorners = 0;
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = cavity.GetRadialEdgeUses(new(i));
            if (uses is not [var a, var b] || a.Face == b.Face)
                return null;
            var firstStep = Array.IndexOf(steps, a.Face);
            var secondStep = Array.IndexOf(steps, b.Face);
            if (firstStep >= 0 && secondStep >= 0)
            {
                if (Math.Abs(firstStep - secondStep) is not (1 or 3))
                    return null;
                edges[i] = [];
                generatedCorners++;
                continue;
            }
            if (firstStep >= 0 || secondStep >= 0)
            {
                var side = Math.Max(firstStep, secondStep);
                var across = firstStep >= 0 ? b.Face : a.Face;
                if (across != portal && across != rounds[side])
                    return null;
                edges[i] = [sources[side].Index];
                continue;
            }
            if (!sourceEdges.TryGetValue(Pair(faces[a.Face.Index][0], faces[b.Face.Index][0]), out var source))
                return null;
            edges[i] = [source];
        }
        return generatedCorners == 4 ? new(new(faces, edges), steps, sources) : null;

        BrepFaceId? ReadSide(Brep body, BrepFaceId cap, int index)
        {
            var expected = index switch
            {
                0 or 3 => stock.Radius,
                1 => stock.Width - stock.Radius,
                _ => stock.Depth - stock.Radius,
            };
            var alongX = index is 1 or 3;
            BrepFaceId? match = null;
            foreach (var id in body.GetFaceEdgeIds(cap))
            {
                var edge = body.GetEdge(id);
                if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                    return null;
                var first = ToMitredBottomLocal(stock.Frame, body.GetVertex(a).Point);
                var last = ToMitredBottomLocal(stock.Frame, body.GetVertex(b).Point);
                if ((alongX ? first.X : first.Y).TightSubtract(expected).Magnitude > budget ||
                    (alongX ? last.X : last.Y).TightSubtract(expected).Magnitude > budget)
                    continue;
                if (match.HasValue || body.MitredBottomOtherFace(id, cap) is not { } next)
                    return null;
                match = next;
            }
            return match;
        }

        static (int, int) Pair(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static bool ReadMitredBottomResultOrigins(Brep cavity, Brep result, MitredBottomCavityOrigins history,
        ShellLineage assembly, ShellLineage published, CancellationToken cancellationToken)
    {
        if (assembly.Faces is not { } faces || faces.Length != result._faces.Length ||
            assembly.Edges is not { } edges || edges.Length != result._edges.Length ||
            edges.Count(origins => origins.Length == 0) != 4 || edges.Any(origins => origins.Length > 1))
            return false;
        var along = new int?[faces.Length];
        for (var i = 0; i < history.StepFaces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (FindMitredRetainedFace(result, cavity.GetFace(history.StepFaces[i])) is not { } side ||
                faces[side.Index].Length != 0 || along[side.Index].HasValue)
                return false;
            along[side.Index] = history.StepSources[i].Index;
        }
        for (var i = 0; i < faces.Length; i++)
            if (faces[i].Length != (along[i].HasValue ? 0 : 1))
                return false;
        published.ReadMitredBottomBoundary(assembly, along);
        return true;
    }

    private static BrepFaceId? FindMitredRetainedFace(Brep body, BrepFace source)
    {
        // Complete portal assembly changes loop ownership and side orientation but
        // retains the actual face form. Missing and repeated uses are both ambiguous.
        BrepFaceId? match = null;
        for (var i = 0; i < body._faces.Length; i++)
        {
            if (!ReferenceEquals(body._faces[i].NurbsForm, source.NurbsForm))
                continue;
            if (match.HasValue)
                return null;
            match = new(i);
        }
        return match;
    }

    private sealed partial class ShellLineage
    {
        public void ReadMitredBottomBoundary(ShellLineage assembled, int?[] along)
        {
            ReadBoundary(assembled);
            FaceSourcesAlongEdges = along;
        }
    }
}
