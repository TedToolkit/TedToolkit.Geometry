// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the enclosed rectangular cavity case in solidcore-ops/tests/blend.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record SealedCavityRoundSite(Brep Box, BrepShellId VoidSide, BrepShellId MaterialSide, BrepShell Outer,
        BrepVertexId[] Vertices, BrepEdgeId[] Edges, BrepLoopId[] Loops, BrepFaceId[] Faces, BrepEdgeId[] Picks);

    internal static bool TryRoundSealedCavityUprights(Brep body, ReadOnlySpan<BrepEdgeId> selected, double radius, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out IReadOnlyList<BrepFaceId> roundFaces)
    {
        rounded = null;
        roundFaces = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (selected.Length is < 1 or > 4 || !(radius > tolerance && tolerance > 0 && double.IsFinite(radius)) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length, body.Regions.Length) !=
            (12, 24, 16, 12, 4, 3) || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 1))
            return false;

        try
        {
            if (!ReadSealedCavityRoundSite(body, selected, tolerance, cancellationToken, out var site) ||
                !CheckCavityRoundSpacing(site, radius, tolerance) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            var working = site.Box;
            var contacts = new List<BrepVertexId>(4 * selected.Length);
            foreach (var pick in site.Picks)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = working.GetEdge(pick);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                    edge is not { CurveLabel: null, MassAttribute: null, IsNativeBareLine: null } ||
                    working.GetVertex(start).MassAttribute is not null || working.GetVertex(end).MassAttribute is not null ||
                    !TryCutLocalCavityUpright(working, pick, start, end, radius, tolerance, cancellationToken, out var cut))
                    return false;
                contacts.AddRange([start, end, new(working.Vertices.Length), new(working.Vertices.Length + 1)]);
                working = cut;
            }

            // Clip each old carrier only after the construction has located both final contacts.
            // Adjacent corner clips therefore use the one original spatial/UV clock.
            if (!RestoreCavityOriginalClocks(site.Box, working, site.Picks, contacts, tolerance, cancellationToken, out var bounded) ||
                !CavityRoundClearsOuter(body, site, bounded, tolerance, cancellationToken))
                return false;
            var candidate = ReplaceCavityRoundShell(body, site, bounded, cancellationToken);
            if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 1) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            rounded = candidate;
            roundFaces = Enumerable.Range(body.Faces.Length, site.Picks.Length).Select(index => new BrepFaceId(index)).ToArray();
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool ReadSealedCavityRoundSite(Brep source, ReadOnlySpan<BrepEdgeId> selected, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out SealedCavityRoundSite? site)
    {
        site = null;
        var material = source.Regions.ToArray().Single(region => !region.IsVoid);
        var cavity = source.Regions.ToArray().Single(region => region is { IsExterior: false, IsVoid: true });
        if (material.Shells.Length != 2 || cavity.Shells is not [var voidId])
            return false;
        var emptySide = source.GetShell(voidId);
        var faces = emptySide.Faces.ToArray().Select(side => side.Face).OrderBy(face => face.Index).ToArray();
        if (faces.Length != 6 || faces.Distinct().Count() != 6 || !emptySide.WireEdges.IsEmpty || emptySide.Vertex.HasValue)
            return false;
        var matched = material.Shells.ToArray().Where(id => Complements(source.GetShell(id))).ToArray();
        if (matched is not [var innerId])
            return false;
        var solidSide = source.GetShell(innerId);
        var outer = source.GetShell(material.Shells.ToArray().Single(id => id != innerId));
        if (outer.Faces.Length != 6 || !outer.WireEdges.IsEmpty || outer.Vertex.HasValue ||
            outer.Faces.ToArray().Any(side => faces.Contains(side.Face)))
            return false;

        if (faces.Any(face => source.GetFace(face) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                ProceduralSweep: null, DraftedSurface: null, Loops.Length: 1 }))
            return false;
        var loops = faces.Select(face => source.GetFace(face).Loops[0]).OrderBy(loop => loop.Index).ToArray();
        if (loops.Distinct().Count() != 6 || loops.Any(loop => source.GetLoop(loop) is not { TrimCount: 4, Edges.Length: 4 }))
            return false;
        var edges = faces.SelectMany(face => source.GetFaceEdgeIds(face)).Distinct().OrderBy(edge => edge.Index).ToArray();
        if (edges.Length != 12)
            return false;
        var vertices = new HashSet<BrepVertexId>();
        foreach (var id in edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = source.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                !HasCertifiedTwoOwnerTrims(source, id, tolerance, requireSameClock: true, token))
                return false;
            vertices.Add(a);
            vertices.Add(b);
        }
        if (vertices.Count != 8)
            return false;
        var vertexIds = vertices.OrderBy(vertex => vertex.Index).ToArray();
        var picks = new BrepEdgeId[selected.Length];
        var distinct = new HashSet<int>();
        for (var i = 0; i < selected.Length; i++)
        {
            var mapped = Array.IndexOf(edges, selected[i]);
            if (mapped < 0 || !distinct.Add(mapped))
                return false;
            picks[i] = new(mapped);
        }

        // The void-facing shell becomes the material side of a positive local box.
        // Its complementary old material-facing shell becomes the local exterior.
        var box = new Brep(vertexIds.Select(source.GetVertex).ToArray(),
            edges.Select(edge => RemapCavityEdge(source.GetEdge(edge), vertex => new(Array.IndexOf(vertexIds, vertex)))).ToArray(),
            loops.Select(loop => RemapCavityLoop(source.GetLoop(loop), edge => new(Array.IndexOf(edges, edge)))).ToArray(),
            faces.Select(face => source.GetFace(face).WithLoops([new(Array.IndexOf(loops, source.GetFace(face).Loops[0]))])).ToArray(),
            [RemapCavityShell(solidSide, new(0), face => new(Array.IndexOf(faces, face))),
                RemapCavityShell(emptySide, new(1), face => new(Array.IndexOf(faces, face)))],
            [new(true, [new(0)]), new(false, [new(1)])], tolerance: source.Tolerance);
        site = new(box, voidId, innerId, outer, vertexIds, edges, loops, faces, picks);
        return true;

        bool Complements(BrepShell shell)
        {
            if (shell.Faces.Length != 6 || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return false;
            var sides = shell.Faces.ToArray().ToHashSet();
            foreach (var use in emptySide.Faces)
                if (!sides.Contains(use with { IsReversed = !use.IsReversed }))
                    return false;
            return true;
        }
    }

    private static bool CheckCavityRoundSpacing(SealedCavityRoundSite site, double radius, double tolerance)
    {
        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> sides = stackalloc BrepFaceId[6];
        if (!TryReadRoundBox(site.Box, site.Picks[0], tolerance, masks, sides, out _, out var size))
            return false;

        var picked = new bool[4];
        foreach (var id in site.Picks)
        {
            var edge = site.Box.GetEdge(id);
            var a = masks[edge.StartVertex!.Value.Index];
            var b = masks[edge.EndVertex!.Value.Index];
            if ((a ^ b) != 4)
                return false;
            picked[a & 3] = true;
        }
        // Each cut and its cylindrical patch lie in their radius-by-radius corner
        // footprint. A strict remaining length separates every pair of footprints.
        return Fits(0, 1, size.X) && Fits(2, 3, size.X) && Fits(0, 2, size.Y) && Fits(1, 3, size.Y) &&
            DiagonalFits(0, 3) && DiagonalFits(1, 2);

        bool Fits(int a, int b, double length)
        {
            var consumed = (picked[a] ? radius : 0) + (picked[b] ? radius : 0);
            return length - consumed > 8 * tolerance;
        }

        bool DiagonalFits(int a, int b) =>
            !picked[a] || !picked[b] || Math.Max(size.X, size.Y) - 2 * radius > 8 * tolerance;
    }

    private static bool TryCutLocalCavityUpright(Brep box, BrepEdgeId pick, BrepVertexId start, BrepVertexId end, double radius,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? cut)
    {
        cut = null;
        var faces = new PlanarTaperFace[6];
        foreach (var use in box.Shells[1].Faces)
        {
            if (use.Face.Index >= faces.Length)
                continue;
            if (!TryReadPlanarRoundFace(box, use, tolerance, out var planar))
                return false;
            faces[use.Face.Index] = planar;
        }
        var from = box.GetVertex(start).Point;
        var to = box.GetVertex(end).Point;
        if (!to.OffsetFrom(from).TryNormalizeDirection(out var axis) ||
            box.GetRadialEdgeUses(pick) is not [var a, var b] || a.Face == b.Face ||
            a.Face.Index >= faces.Length || b.Face.Index >= faces.Length ||
            !TryReadPlanarRoundCap(box, faces, faces[a.Face.Index], faces[b.Face.Index], pick, start, out var first) ||
            !TryReadPlanarRoundCap(box, faces, faces[a.Face.Index], faces[b.Face.Index], pick, end, out var last) ||
            first.Face.Id == last.Face.Id || axis.Dot(first.Face.Inward) < 1 - AngularRoundoff ||
            -axis.Dot(last.Face.Inward) < 1 - AngularRoundoff ||
            ReadOpenRoundSide(faces[a.Face.Index], faces[b.Face.Index], first.FirstEnd, first.SecondEnd, from) != 1 ||
            ReadOpenRoundSide(faces[a.Face.Index], faces[b.Face.Index], last.FirstEnd, last.SecondEnd, to) != 1)
            return false;

        return TryCompletePlanarOpenBlend(box, pick, start, end, faces, faces[a.Face.Index], faces[b.Face.Index], first, last,
            axis, side: 1, size: radius, chamfer: false, tolerance, preserveShortenedForms: true, clipAuthoredClocks: true, token, out cut);
    }

    private static bool RestoreCavityOriginalClocks(Brep original, Brep built, BrepEdgeId[] picks, List<BrepVertexId> contacts,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? restored)
    {
        restored = null;
        var edges = built.Edges.ToArray();
        var loops = built.Loops.ToArray();
        var edited = picks.ToHashSet();
        var trimEdits = new Dictionary<BrepLoopId, BrepTrim[]>();
        for (var i = 0; i < original.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var authored = original.GetEdge(id);
            var cut = edges[i];
            if (edited.Contains(id) || cut.Interval == authored.Interval)
                continue;
            if (!cut.Interval.IsContainedBy(authored.Interval))
                return false;
            edges[i] = (authored with
            {
                StartVertex = cut.StartVertex,
                EndVertex = cut.EndVertex,
                Interval = cut.Interval,
            }).WithNativeCarrier(authored.IsNativeBareLine, authored.NativeLineBasis);

            var current = built.GetRadialEdgeUses(id).ToArray();
            foreach (var use in original.GetRadialEdgeUses(id))
            {
                var from = original.GetFace(use.Face).Loops[use.LoopIndex];
                var originalTrim = original.GetLoop(from).GetTrim(use.TrimIndex);
                var kept = current.Single(next => next.Face == use.Face && next.LoopIndex == use.LoopIndex && next.IsUpper == use.IsUpper);
                var owner = built.GetFace(kept.Face).Loops[kept.LoopIndex];
                if (!trimEdits.TryGetValue(owner, out var trims))
                {
                    var loop = loops[owner.Index];
                    trimEdits.Add(owner, trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray());
                }
                var curve = originalTrim.ParameterCurve is BoundedUvCurve existing ? existing.Source : originalTrim.ParameterCurve;
                trims[kept.TrimIndex] = originalTrim with { ParameterCurve = new BoundedUvCurve(curve, cut.Interval) };
            }
            edited.Add(id);
        }
        foreach (var (id, trims) in trimEdits)
            loops[id.Index] = new(trims);

        var faces = built.Faces.ToArray();
        var shells = built.Shells.ToArray();
        var regions = built.Regions.ToArray();
        var candidate = new Brep(built.Vertices.ToArray(), edges, loops, faces, shells, regions, tolerance: original.Tolerance);
        var scale = Math.Max(1, original.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude));
        var reach = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale));
        if (!TryCoverTaperedWedgeRoundoff(candidate, contacts.ToArray(), reach, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, tolerance: original.Tolerance);
        foreach (var id in edited)
            if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                return false;
        for (var i = original.Edges.Length; i < candidate.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(candidate, new(i), tolerance, requireSameClock: true, token))
                return false;
        restored = candidate;
        return true;
    }

    private static bool CavityRoundClearsOuter(Brep body, SealedCavityRoundSite site, Brep cavity, double tolerance, CancellationToken token)
    {
        foreach (var use in site.Outer.Faces)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetFace(use.Face) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null } ||
                !TryReadPlanarRoundFace(body, use, tolerance, out var plane) || plane.Corners.Length != 4)
                return false;
            var anchor = new RoundedVector3d(plane.Corners[0]);
            var inward = new RoundedVector3d(plane.Inward);
            for (var i = 0; i < body.Vertices.Length; i++)
            {
                var id = new BrepVertexId(i);
                var point = body.GetVertex(id).Point;
                if (!site.Vertices.Contains(id) && !plane.Corners.Contains(point) && !Inside(point))
                    return false;
            }
            foreach (var face in cavity.Faces)
            {
                foreach (var weight in face.Surface.Weights)
                    if (!(weight > 0))
                        return false;
                foreach (var control in face.Surface.ControlPoints)
                    if (!Inside(control))
                        return false;
            }

            bool Inside(Point3d point) => (new RoundedVector3d(point) - anchor).Dot(inward).Low > tolerance;
        }
        return true;
    }

    private static Brep ReplaceCavityRoundShell(Brep source, SealedCavityRoundSite site, Brep cavity, CancellationToken token)
    {
        var vertexCount = source.Vertices.Length;
        var edgeCount = source.Edges.Length;
        var loopCount = source.Loops.Length;
        var faceCount = source.Faces.Length;
        var vertices = new BrepVertex[vertexCount + cavity.Vertices.Length - site.Vertices.Length];
        var edges = new BrepEdge[edgeCount + cavity.Edges.Length - site.Edges.Length];
        var loops = new BrepLoop[loopCount + cavity.Loops.Length - site.Loops.Length];
        var faces = new BrepFace[faceCount + cavity.Faces.Length - site.Faces.Length];
        source.Vertices.CopyTo(vertices);
        source.Edges.CopyTo(edges);
        source.Loops.CopyTo(loops);
        source.Faces.CopyTo(faces);
        for (var i = 0; i < cavity.Vertices.Length; i++)
            vertices[Vertex(new(i)).Index] = cavity.Vertices[i];
        for (var i = 0; i < cavity.Edges.Length; i++)
            edges[Edge(new(i)).Index] = RemapCavityEdge(cavity.Edges[i], Vertex);
        for (var i = 0; i < cavity.Loops.Length; i++)
            loops[Loop(new(i)).Index] = RemapCavityLoop(cavity.Loops[i], Edge);
        for (var i = 0; i < cavity.Faces.Length; i++)
            faces[Face(new(i)).Index] = cavity.Faces[i].WithLoops(cavity.Faces[i].Loops.ToArray().Select(Loop).ToArray());
        var shells = source.Shells.ToArray();
        shells[site.VoidSide.Index] = RemapCavityShell(cavity.Shells[1], shells[site.VoidSide.Index].Region, Face);
        shells[site.MaterialSide.Index] = RemapCavityShell(cavity.Shells[0], shells[site.MaterialSide.Index].Region, Face);

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < source.Edges.Length; i++)
            if (!site.Edges.Contains(new(i)))
                radials[i] = source.GetAuthoredRadialUses(i);
        for (var i = 0; i < cavity.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            radials[Edge(new(i)).Index] = cavity.GetRadialEdgeUses(new(i)).ToArray().Select(use => use with { Face = Face(use.Face) }).ToArray();
        }
        return new Brep(vertices, edges, loops, faces, shells, source.Regions.ToArray(), radials, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);

        BrepVertexId Vertex(BrepVertexId local) => local.Index < site.Vertices.Length
            ? site.Vertices[local.Index] : new(vertexCount + local.Index - site.Vertices.Length);
        BrepEdgeId Edge(BrepEdgeId local) => local.Index < site.Edges.Length
            ? site.Edges[local.Index] : new(edgeCount + local.Index - site.Edges.Length);
        BrepLoopId Loop(BrepLoopId local) => local.Index < site.Loops.Length
            ? site.Loops[local.Index] : new(loopCount + local.Index - site.Loops.Length);
        BrepFaceId Face(BrepFaceId local) => local.Index < site.Faces.Length
            ? site.Faces[local.Index] : new(faceCount + local.Index - site.Faces.Length);
    }

    private static BrepEdge RemapCavityEdge(BrepEdge edge, Func<BrepVertexId, BrepVertexId> map) =>
        edge with { StartVertex = map(edge.StartVertex!.Value), EndVertex = map(edge.EndVertex!.Value) };

    private static BrepLoop RemapCavityLoop(BrepLoop loop, Func<BrepEdgeId, BrepEdgeId> map) =>
        new(Enumerable.Range(0, loop.TrimCount).Select(i =>
        {
            var trim = loop.GetTrim(i);
            return trim with { Edge = map(trim.Edge!.Value) };
        }).ToArray());

    private static BrepShell RemapCavityShell(BrepShell shell, BrepRegionId region, Func<BrepFaceId, BrepFaceId> map) =>
        new(region, shell.Faces.ToArray().Select(use => use with { Face = map(use.Face) }).ToArray());
}
