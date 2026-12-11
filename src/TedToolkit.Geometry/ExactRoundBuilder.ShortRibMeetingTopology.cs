// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Three guide edges of the canonical closed conical stock produced by AssembleShortRib.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool IsRestoredShortRibMeeting(Brep source) =>
        (source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length) == (10, 21, 14, 11) &&
        source.Faces[7].SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Circle, First.Kind: BlendSupportKind.Cone,
            Second.Kind: BlendSupportKind.Cone } &&
        source.Faces[8].SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic, First.Kind: BlendSupportKind.Cone,
            Second.Kind: BlendSupportKind.Plane } &&
        source.Faces[9].SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic, First.Kind: BlendSupportKind.Cone,
            Second.Kind: BlendSupportKind.Plane };

    private static bool HasRetainedShortRibOpening(Brep source, Brep candidate, BrepFaceId wallId, BrepVertexId anchor,
        double tolerance)
    {
        var before = source.GetFace(wallId);
        var after = candidate.GetFace(wallId);
        if (anchor.Index != 0 || wallId.Index != 1 || before.Loops is not [var outer, var inner] ||
            !before.Loops.SequenceEqual(after.Loops) || !ReferenceEquals(before.NurbsForm, after.NurbsForm) ||
            before.NurbsForm is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } form ||
            form.RecognizeAnalyticSupport(0) is not ConeSurface3d cone || !form.LiesOnAnalyticSupport(cone) ||
            !AffineSurfaceChart.TryCreate(source.Faces[0].NurbsForm, out _) || source.GetLoop(outer).TrimCount != 4 ||
            !source.CheckBrep(BrepValidationLevel.Full).IsValid || !source.CheckOutwardSolid().IsOutward)
            return false;
        var hole = source.GetLoop(inner);
        var kept = candidate.GetLoop(inner);
        if (hole.TrimCount != 4 || kept.TrimCount != hole.TrimCount)
            return false;
        foreach (var face in source.Faces[7..])
            if (face.SurfaceLabel is not ExactRoundFaceLabel label || !CertifyExactRoundForm(label, face.NurbsForm))
                return false;
        for (var j = 0; j < kept.TrimCount; j++)
        {
            var trim = kept.GetTrim(j);
            if (trim.Edge is not { } id || trim != hole.GetTrim(j) || candidate.GetEdge(id) != source.GetEdge(id) ||
                !candidate.TryBoundShortRibMeetingTrim(id, tolerance, out _, default))
                return false;
        }
        return true;
    }

    internal static BrepFaceId[] ShortRibMeetingFaces(ReadOnlySpan<BrepEdgeRound> rounds) =>
        rounds.ToArray().Select(r => new BrepFaceId(r.Edge.Index switch
            { 9 => 7, 5 => 8, 8 => 9, _ => throw new ArgumentOutOfRangeException(nameof(rounds)) })).ToArray();

    // SolidCore round_too_small uses the least turn over the five native edge stations.
    private static bool CheckShortRibSectionSize(Brep body, BrepEdgeRound round, CancellationToken token,
        out BrepRoundTooSmallRefusal? refusal)
    {
        refusal = null;
        var edge = body.GetEdge(round.Edge);
        if (body.GetRadialEdgeUses(round.Edge) is not [var a, var b] ||
            !body.TryReadRadialFaceSides(a.Face, b.Face, out var sideA, out var sideB, requireMaterial: true) ||
            !HasHeldRoundTrim(body, a, round.Edge, edge.Interval) || !HasHeldRoundTrim(body, b, round.Edge, edge.Interval))
            return false;

        var turn = Math.PI;
        ReadOnlySpan<double> stations = [.34, .78, .55, .12, .93];
        foreach (var station in stations)
        {
            token.ThrowIfCancellationRequested();
            var t = edge.Interval.Evaluate(station);
            if (!body.TryGetEdgeUseBinormal(a, t, sideA, out var first) ||
                !body.TryGetEdgeUseBinormal(b, t, sideB, out var second))
                return false;
            turn = Math.Min(turn, Math.Atan2(first.FaceNormal.Cross(second.FaceNormal).Length,
                first.FaceNormal.Dot(second.FaceNormal)));
        }
        if (!(turn > Math.PI / 360))
            return false;
        var reach = 1 / Math.Cos(turn / 2) - 1;
        var zone = Math.Max(edge.Tolerance, body.Tolerance);
        var minimumWidthRadius = 8 * body.Tolerance / (2 * Math.Sin(turn / 2)) * (1 + 1e-6);
        if (!(reach > 0 && double.IsFinite(reach))) return false;
        if (round.Radius * reach < zone || round.Radius < minimumWidthRadius)
        {
            if (!body.TryBoundEdgeTrimGap(round.Edge, zone, out _, token))
                return false;
            refusal = new(round.Edge, turn, zone, Math.Max(zone / reach, minimumWidthRadius));
        }
        return true;
    }

    internal static bool TryRoundShortRibMeeting(Brep body, ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepRoundTooSmallRefusal? refusal)
    {
        rounded = null;
        refusal = null;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (7, 12, 8, 8) ||
            rounds.Length != 3 || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2)
            return false;
        var radius = rounds[0].Radius;
        if (!rounds.ToArray().Select(r => r.Edge.Index).Order().SequenceEqual([5, 8, 9]) ||
            rounds.ToArray().Any(r => r.Radius != radius) || !(radius > 32 * tolerance && double.IsFinite(radius)))
            return false;
        // Validate the complete source incidence before using the canonical sweep/union indices below.
        (int Start, int End)[] oldIncidence = [(0,1),(0,0),(1,1),(2,3),(3,4),(4,2),(5,6),(6,7),(7,5),(2,5),(3,6),(4,7)];
        int[][] oldLoops = [[-2],[2,1,-3,-1],[3],[-6,12,9,-10],[4,5,6],[10,7,-11,-4],[11,8,-12,-5],[-9,-8,-7]];
        int[][] faceLoops = [[0],[1,3],[2],[4],[5],[6],[7]];
        for (var i = 0; i < oldIncidence.Length; i++)
        {
            var edge = body.Edges[i];
            if ((edge.StartVertex?.Index, edge.EndVertex?.Index) != (oldIncidence[i].Start, oldIncidence[i].End) ||
                i >= 3 && i != 10 && edge.MassAttribute is not null)
                return false;
        }
        foreach (var i in new[] { 2, 4, 5, 7 })
            if (body.Vertices[i].MassAttribute is not null)
                return false;
        for (var i = 0; i < oldLoops.Length; i++)
        {
            var loop = body.Loops[i];
            if (loop.TrimCount != oldLoops[i].Length)
                return false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } e || (trim.IsReversed ? -1 : 1) * (e.Index + 1) != oldLoops[i][j])
                    return false;
            }
        }
        for (var i = 0; i < faceLoops.Length; i++)
        {
            var f = body.Faces[i];
            if (f.FirstSideIsReversed || !f.Loops.ToArray().Select(l => l.Index).SequenceEqual(faceLoops[i]) ||
                i is 4 or 5 && (f.SurfaceLabel is not null || f.ProceduralBlend is not null || f.ProceduralSweep is not null ||
                    f.DraftedSurface is not null || f.ScrewSweepDefinition is not null || f.NativeScrewProvenance is not null ||
                    f.OffsetDefinition is not null || f.ModeledDomain is { } modeled && modeled != f.NurbsForm.ActiveSurfaceBounds))
                return false;
        }
        foreach (var sh in body.Shells)
            if (sh.Faces.Length != 7 || sh.AuthoredFaces.Length != 7 || sh.Vertex is not null || !sh.WireEdges.IsEmpty ||
                sh.Faces.ToArray().Any(f => f.IsReversed != sh.Faces[0].IsReversed))
                return false;
        if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        try
        {
            if (!TryPrepareShortRibMeeting(body, new(9), new(5), new(5), radius, tolerance, token, out var low) ||
                !TryPrepareShortRibMeeting(body, new(9), new(8), new(5), radius, tolerance, token, out var high) ||
                low.Root.Surface.RecognizeAnalyticSupport(0) is not TorusSurface3d torus)
                return false;
            foreach (var round in rounds)
                if (!CheckShortRibSectionSize(body, round, token, out refusal) || refusal.HasValue)
                    return false;
            var unit = new ParameterInterval(0, 1);
            BrepVertex[] vertices = [.. body.Vertices, default, default, default, default, default, default];
            var edges = new BrepEdge[21];
            body.Edges.CopyTo(edges);
            var loops = new BrepLoop[11];
            body.Loops.CopyTo(loops);
            var faces = new BrepFace[10];
            body.Faces.CopyTo(faces);
            var trims = new Dictionary<(int Face, int Edge), ICurve3d>();
            for (var i = 0; i < 7; i++)
                foreach (var l in body.Faces[i].Loops)
                    foreach (var use in body.GetLoop(l).Edges)
                        trims[(i, use.Edge.Index)] = use.ParameterCurve;
            var wall = body.Faces[1].NurbsForm;
            var root = low.Root.Surface;
            if (!SeparateBands() || !PrepareEnd(low, false) || !PrepareEnd(high, true) ||
                !Rail(9, 2, 5, 7, 1, root, low.BetweenRounds.FirstTrim.Evaluate(0), high.BetweenRounds.FirstTrim.Evaluate(0), wall) ||
                !Rail(12, 8, 9, 7, 4, root, low.BetweenRounds.FirstTrim.Evaluate(1), high.BetweenRounds.FirstTrim.Evaluate(1), low.Shallow) ||
                !Rail(11, 4, 7, 5, 1, low.Steep, low.OnSteep.FirstTrim.Evaluate(0), high.OnSteep.FirstTrim.Evaluate(0), wall))
                return false;
            loops[3] = Loop(1, -6,12,9,-10);
            loops[4] = Loop(3, 4,5,14);
            loops[5] = Loop(4, 13,19,7,-11,-4,-18);
            loops[6] = Loop(5, 11,8,-21,-12,20,-5);
            loops[7] = Loop(6, -15,-8,-7);
            loops[8] = Loop(7, 10,17,-13,-16);
            loops[9] = Loop(8, 6,16,18,-14,-20);
            // The upper end uses the same ordered U,V chart as the lower one. Its material shell
            // takes the other side, leaving this loop in the positive chart orientation.
            loops[10] = Loop(9, 17,19,-15,-21,9);
            faces[4] = Extended(4, low.Shallow);
            faces[5] = Extended(5, low.Steep);
            faces[7] = new(root, [new(8)], false, surfaceLabel: low.Root.Definition);
            faces[8] = new(low.End.Surface, [new(9)], false, surfaceLabel: low.End.Definition);
            faces[9] = new(high.End.Surface, [new(10)], true, surfaceLabel: high.End.Definition);
            var shells = body.Shells.ToArray();
            for (var i = 0; i < shells.Length; i++)
            {
                var s = shells[i];
                var reverse = s.Faces[0].IsReversed;
                shells[i] = new(s.Region, [.. s.Faces, new(new(7), reverse), new(new(8), reverse), new(new(9), !reverse)]);
            }
            var radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < 3; i++)
                radial[i] = body.GetAuthoredRadialUses(i);
            var candidate = Make(vertices);
            var changedVertices = new BrepVertexId[] { new(2),new(4),new(5),new(7),new(8),new(9),new(10),new(11),new(12),new(13) };
            var ceiling = Math.Min(tolerance / 8, CertifiedGeometry.Gamma(2048) *
                Math.Max(1, Math.Max(wall.GetControlNetBounds().MaximumMagnitude, root.GetControlNetBounds().MaximumMagnitude)));
            if (!TryCoverTaperedWedgeRoundoff(candidate, changedVertices, ceiling, out var covered))
                return false;
            candidate = Make(covered);
            for (var i = 3; i < edges.Length; i++)
                if (!candidate.TryBoundShortRibMeetingTrim(new(i), tolerance, out _, token))
                    return false;
            if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            rounded = candidate;
            return true;

            bool SeparateBands()
            {
                if (!AffineSurfaceChart.TryCreate(body.Faces[0].NurbsForm, out var near) ||
                    !AffineSurfaceChart.TryCreate(body.Faces[2].NurbsForm, out var far))
                    return false;
                var a = low.BetweenRounds.Curve.Evaluate(0);
                var b = high.BetweenRounds.Curve.Evaluate(0);
                var chord = b.OffsetFrom(a);
                if (!chord.TryNormalizeDirection(out var across))
                    return false;
                var midpoint = a.Along(chord, .5);
                var nearSide = Math.Sign(midpoint.OffsetFrom(near.Frame.Origin).Dot(near.Frame.ZAxis));
                var farSide = Math.Sign(midpoint.OffsetFrom(far.Frame.Origin).Dot(far.Frame.ZAxis));
                foreach (var form in new[] { root, low.End.Surface, high.End.Surface })
                    foreach (var p in form.ControlPoints)
                        if (p.OffsetFrom(near.Frame.Origin).Dot(near.Frame.ZAxis) * nearSide <= tolerance ||
                            p.OffsetFrom(far.Frame.Origin).Dot(far.Frame.ZAxis) * farSide <= tolerance ||
                            ReferenceEquals(form, low.End.Surface) && p.OffsetFrom(midpoint).Dot(across) >= -tolerance ||
                            ReferenceEquals(form, high.End.Surface) && p.OffsetFrom(midpoint).Dot(across) <= tolerance)
                            return false;
                return true;
            }

            bool PrepareEnd(ShortRibMeetingSide s, bool upper)
            {
                var k = upper ? 1 : 0;
                var source = upper ? 3 : 0;
                var x = 2 + source;
                var t = 4 + source;
                var p = 8 + k;
                var h = 10 + k;
                var q = 12 + k;
                var endFace = 8 + k;
                var cap = 3 + source;
                vertices[x] = new(s.BetweenRounds.Curve.Evaluate(0));
                vertices[t] = new(s.OnSteep.Curve.Evaluate(0));
                vertices[p] = new(s.BetweenRounds.Curve.Evaluate(1));
                vertices[h] = new(s.OnShallow.Curve.Evaluate(1));
                vertices[q] = new(s.OnSteep.Curve.Evaluate(1));
                Trace(15 + k, x, p, 7, endFace, s.BetweenRounds);
                Trace(17 + k, p, h, 4, endFace, s.OnShallow);
                Trace(19 + k, t, q, 5, endFace, s.OnSteep);
                return Shorten(3 + source, x, h, 4, cap) && Shorten(4 + source, t, q, 5, cap) &&
                    Rail(5 + source, t, x, endFace, 1, s.End.Surface, s.OnSteep.SecondTrim.Evaluate(0),
                        s.BetweenRounds.SecondTrim.Evaluate(0), wall) &&
                    Rail(13 + k, q, h, endFace, cap, s.End.Surface, s.OnSteep.SecondTrim.Evaluate(1),
                        s.OnShallow.SecondTrim.Evaluate(1), body.Faces[cap].NurbsForm);
            }

            bool Shorten(int slot, int oldVertex, int replacement, int firstFace, int cap)
            {
                var edge = edges[slot];
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, new(edge.Curve.DomainStart, edge.Curve.DomainEnd))
                        is not { Degree: 1, ControlPoints.Length: 2 } line ||
                    !(line.Weights.IsEmpty || line.Weights is [var a, var b] && a == b))
                    return false;
                var delta = line.ControlPoints[1].OffsetFrom(line.ControlPoints[0]);
                var fraction = vertices[replacement].Point.OffsetFrom(line.ControlPoints[0]).Dot(delta) / delta.LengthSquared;
                var cut = double.Lerp(line.DomainStart, line.DomainEnd, fraction);
                if (!(edge.Interval.Min < cut && cut < edge.Interval.Max) ||
                    vertices[replacement].Point.OffsetFrom(line.Evaluate(cut)).Length > tolerance / 4)
                    return false;
                var atStart = edge.StartVertex?.Index == oldVertex;
                var span = atStart ? new(cut, edge.Interval.Max) : new ParameterInterval(edge.Interval.Min, cut);
                edges[slot] = edge with { Interval = span, StartVertex = atStart ? new(replacement) : edge.StartVertex,
                    EndVertex = atStart ? edge.EndVertex : new(replacement) };
                foreach (var f in new[] { firstFace, cap })
                {
                    var old = trims[(f, slot)];
                    while (old is BoundedUvCurve bounded)
                        old = bounded.Source;
                    trims[(f, slot)] = new BoundedUvCurve(old, span);
                }
                return true;
            }

            void Trace(int id, int a, int b, int f, int g, ConicalNotchTurnTrace trace)
            {
                edges[id] = new(trace.Curve, unit, new(a), new(b));
                trims[(f, id)] = trace.FirstTrim;
                trims[(g, id)] = trace.SecondTrim;
            }

            bool Rail(int id, int a, int b, int f, int g, BSplineSurface author, Point2d start, Point2d finish, BSplineSurface support)
            {
                if (Math.Abs(start.Y - finish.Y) > CertifiedGeometry.Gamma(256) * (1 + Math.Abs(start.Y)) ||
                    !TryMakeShortRibRail(author, start.X, finish.X, start.Y, support, torus.Frame, tolerance, token, out var r))
                    return false;
                edges[id] = new(r.Carrier, unit, new(a), new(b));
                trims[(f, id)] = r.OnAuthor;
                trims[(g, id)] = r.OnSupport;
                return true;
            }

            BrepLoop Loop(int f, params int[] signed) => new(signed.Select(code =>
            {
                var id = Math.Abs(code) - 1;
                return new BrepTrim(new BrepEdgeId(id), null, code < 0, trims[(f, id)]);
            }).ToArray());

            BrepFace Extended(int id, BSplineSurface s) => new BrepFace(s, body.Faces[id].Loops.ToArray(), false,
                body.Faces[id].MassAttribute).WithTolerance(body.Faces[id].Tolerance);
            Brep Make(BrepVertex[] vs) => new(vs, edges, loops, faces, shells, body.Regions.ToArray(), radial, tolerance: body.Tolerance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}

public sealed partial class Brep
{
    // Non-isoparametric sections on the conic canal require piecewise polynomial enclosures.
    // Verify the authored trim on both owners before requesting that whole-interval proof.
    internal bool TryBoundShortRibMeetingTrim(BrepEdgeId edge, double within, out double gap, CancellationToken token)
    {
        gap = 0;
        if (GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face)
            return false;
        var clock = GetEdge(edge).Interval;
        foreach (var use in new[] { a, b })
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != edge || trim.IsReversed != use.IsUpper ||
                !clock.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                return false;
        }
        return TryBoundEdgeTrimGap(edge, within, out gap, token, usePiecewiseSplineProof: true);
    }
}
