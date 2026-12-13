// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the exact chamfer stock in solidcore-ops/tests/blend.rs,
// rounds_meet_a_chord_round_at_a_chamfered_notch.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record PlanarNotchChamfer(PlanarTaperFace First, PlanarTaperFace Second, PlanarTaperCap Far,
        PlanarTaperCap Notch, BrepVertexId FarCorner, BrepVertexId NotchCorner, BrepVertexId FirstTip,
        BrepVertexId SecondTip, BrepEdgeId FirstExtension, BrepEdgeId SecondExtension, Vector3d Along, Point3d FirstContact, Point3d SecondContact, double Roundoff);

    private static bool TryChamferPlanarNotchRim(Brep body, BrepEdgeId guide, double setback, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId chamferFace)
    {
        result = null;
        chamferFace = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (9, 21, 14, 9))
            return false;

        try
        {
            if (!TryReadPlanarNotchChamfer(body, guide, setback, tolerance, token, out var stock) ||
                !TryAssemblePlanarNotchChamfer(body, guide, stock, tolerance, token, out result))
                return false;

            token.ThrowIfCancellationRequested();
            chamferFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadPlanarNotchChamfer(Brep body, BrepEdgeId guide, double setback, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PlanarNotchChamfer? result)
    {
        result = null;
        if (!TryReadTaperFaces(body, tolerance, out var faces) ||
            body.GetEdge(guide) is not { StartVertex: { } start, EndVertex: { } end } ||
            body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face)
            return false;

        var (first, second) = (faces[a.Face.Index], faces[b.Face.Index]);
        if (Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
            !TryReadPlanarRoundCap(body, faces, first, second, guide, start, out var far) ||
            !TryReadPlanarRoundCap(body, faces, first, second, guide, end, out var notch))
            return false;

        for (var i = 0; i < body.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: false, token))
                return false;

        var origin = body.GetVertex(start).Point;
        var last = body.GetVertex(end).Point;
        var scale = Math.Max(1, body.Vertices.ToArray().Max(v => Math.Max(v.Point.MaximumMagnitude, v.Point.OffsetFrom(origin).Length)));
        var roundoff = scale * CertifiedGeometry.Gamma(256);
        if (!(roundoff <= Math.Min(body.Tolerance, tolerance) / 16) || !(setback > 8 * tolerance))
            return false;

        // Both legs of the notch-side cap reach an original vertex at the requested setback.
        // The other cap still has room on both legs.
        if (!AtNotch(notch, last))
            (start, end, origin, last, far, notch) = (end, start, last, origin, notch, far);
        if (!AtNotch(notch, last) ||
            !last.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along) ||
            length <= 8 * tolerance || far.Face.Id == notch.Face.Id ||
            far.Face.Inward.Dot(along) < 1 - AngularRoundoff ||
            notch.Face.Inward.Dot(along) > AngularRoundoff - 1 ||
            ReadOpenRoundSide(first, second, far.FirstEnd, far.SecondEnd, origin) != 1 ||
            ReadOpenRoundSide(first, second, notch.FirstEnd, notch.SecondEnd, last) != 1 ||
            OpeningLeg(far.FirstEdge, start, far.FirstEnd, second.Inward) is not { } firstContact ||
            OpeningLeg(far.SecondEdge, start, far.SecondEnd, first.Inward) is not { } secondContact ||
            OtherEnd(notch.FirstEdge, end) is not { } firstTip ||
            OtherEnd(notch.SecondEdge, end) is not { } secondTip || firstTip == secondTip)
            return false;

        foreach (var face in faces)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetFace(face.Id) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null })
                return false;
        }

        // The facet stops at the notch wall. Its two rails continue farther along
        // original edges in the section plane, outside the facet's active interval.
        var inward = first.Inward.Add(second.Inward);
        if (FindExtension(firstTip, out var farFirstTip) is not { } firstExtension ||
            FindExtension(secondTip, out var farSecondTip) is not { } secondExtension ||
            farFirstTip == farSecondTip)
            return false;

        // Only the two guide vertices may lie in the removed region.
        // Other coplanar vertices must be endpoints of the two proved extensions.
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepVertexId(i);
            var vertex = body.GetVertex(id);
            var side = vertex.Point.OffsetFrom(origin).Dot(inward) - setback;
            if (id == start || id == end)
            {
                if (!(side < -8 * tolerance) || vertex.MassAttribute is not null)
                    return false;
            }
            else if (id == firstTip || id == secondTip || id == farFirstTip || id == farSecondTip)
            {
                if (!(Math.Abs(side) <= roundoff))
                    return false;
            }
            else if (!(side > 8 * tolerance))
                return false;
        }

        foreach (var id in new[] { guide, notch.FirstEdge, notch.SecondEdge })
            if (body.GetEdge(id) is not { MassAttribute: null, CurveLabel: null })
                return false;
        foreach (var id in new[] { first.Id, second.Id, notch.Face.Id, far.Face.Id })
            if (body.GetFace(id).MassAttribute is not null)
                return false;
        if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        result = new(first, second, far, notch, start, end, firstTip, secondTip, firstExtension, secondExtension,
            along, firstContact, secondContact, roundoff);
        return true;

        bool AtNotch(PlanarTaperCap cap, Point3d point) =>
            Near(cap.FirstEnd, point.Along(second.Inward, setback), roundoff) &&
            Near(cap.SecondEnd, point.Along(first.Inward, setback), roundoff);

        Point3d? OpeningLeg(BrepEdgeId id, BrepVertexId corner, Point3d tip, Vector3d direction)
        {
            var vector = tip.OffsetFrom(origin);
            var legLength = vector.Dot(direction);
            var contact = origin.Along(direction, setback);
            return legLength - setback > 8 * tolerance && Near(tip, origin.Along(direction, legLength), roundoff) &&
                OtherEnd(id, corner) is not null ? contact : null;
        }

        BrepEdgeId? FindExtension(BrepVertexId tip, out BrepVertexId other)
        {
            other = default;
            BrepEdgeId? extension = null;
            var point = body.GetVertex(tip).Point;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (OtherEnd(id, tip) is not { } endpoint)
                    continue;
                var relative = body.GetVertex(endpoint).Point.OffsetFrom(point);
                var advance = relative.Dot(along);
                if (advance <= 8 * tolerance || relative.Subtract(along.Scale(advance)).Length > roundoff)
                    continue;
                if (extension.HasValue)
                    return null;
                extension = id;
                other = endpoint;
            }
            return extension;
        }

        BrepVertexId? OtherEnd(BrepEdgeId id, BrepVertexId corner)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == corner ? edge.EndVertex : edge.EndVertex == corner ? edge.StartVertex : null;
        }
    }

    private static bool TryAssemblePlanarNotchChamfer(Brep body, BrepEdgeId guide, PlanarNotchChamfer site,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertices = body.Vertices.ToArray();
        var edges = new BrepEdge[body.Edges.Length + 1];
        var faces = new BrepFace[body.Faces.Length + 1];
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Edges.CopyTo(edges);
        body.Faces.CopyTo(faces);
        body.Loops.CopyTo(loops);

        // Reuse the slots of the two removed corners. The notch-side endpoints are the
        // original vertices, still used by their upright and top edges.
        var farFirst = site.FarCorner;
        var farSecond = site.NotchCorner;
        vertices[farFirst.Index] = new(site.FirstContact);
        vertices[farSecond.Index] = new(site.SecondContact);
        if (!Clip(site.Far.FirstEdge, farFirst) || !Clip(site.Far.SecondEdge, farSecond))
            return false;

        var newLoop = new BrepLoopId(body.Loops.Length);
        var newFace = new BrepFaceId(body.Faces.Length);
        var retired = new[] { guide, site.Notch.FirstEdge, site.Notch.SecondEdge };
        BrepEdgeId[] perimeter = [.. retired, new(body.Edges.Length)];
        BrepVertexId[] corners = [farFirst, site.FirstTip, site.SecondTip, farSecond];
        BrepFaceId[] owners = [site.First.Id, site.Notch.Face.Id, site.Second.Id, site.Far.Face.Id];
        for (var i = 0; i < perimeter.Length; i++)
        {
            var first = corners[i];
            var last = corners[(i + 1) % corners.Length];
            var line = new LineSegment3d(vertices[first.Index].Point, vertices[last.Index].Point);
            edges[perimeter[i].Index] = new(line, new(0, 1), first, last);
        }

        for (var i = 0; i < owners.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (!Rewrite(owners[i], perimeter[i]))
                return false;
        }

        if (!site.SecondContact.OffsetFrom(site.FirstContact).TryNormalizeDirection(out var across))
            return false;
        var inward = site.First.Inward.Add(site.Second.Inward);
        var reverse = site.Along.Cross(across).Dot(inward) < 0;
        var plane = new PlanarSurface3d(site.FirstContact, site.Along, reverse ? across.Scale(-1) : across);
        var domain = Bounds2d.Empty;
        foreach (var corner in corners)
        {
            var point = vertices[corner.Index].Point;
            if (Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) > site.Roundoff)
                return false;
            domain = domain.Include(plane.GetParameters(point));
        }

        var bevel = new BrepFace(plane, domain, [newLoop]);
        var trims = new BrepEdgeUse[perimeter.Length];
        for (var i = 0; i < trims.Length; i++)
        {
            var id = perimeter[reverse ? trims.Length - 1 - i : i];
            trims[i] = new(id, reverse, ProjectPlane(bevel, edges[id.Index]));
        }
        loops[newLoop.Index] = new(trims);
        faces[newFace.Index] = bevel;

        var shells = body.Shells.ToArray();
        for (var s = 0; s < shells.Length; s++)
        {
            var shell = shells[s];
            var flip = body.GetRegion(shell.Region).IsVoid;
            for (var i = 0; i < owners.Length; i++)
            {
                var side = shell.Faces.ToArray().Single(use => use.Face == owners[i]);
                var loop = loops[faces[owners[i].Index].Loops[0].Index];
                var trim = loop.Edges.ToArray().Single(use => use.Edge == perimeter[i]);
                if ((side.IsReversed ^ trim.IsReversed) == (flip ^ reverse))
                    return false;
            }
            shells[s] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(newFace, flip)], shell.WireEdges.ToArray(), shell.Vertex);
        }

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (retired.Contains(id) || body.GetAuthoredRadialUses(i) is not { } held)
                continue;
            radials[i] = Array.ConvertAll(held, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var slot = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j).Edge == id &&
                    loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = slot };
            });
        }

        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [farFirst, farSecond], site.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        foreach (var id in perimeter.Concat([site.Far.FirstEdge, site.Far.SecondEdge]))
            if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                return false;
        if (!HasCertifiedTwoOwnerTrims(candidate, site.FirstExtension, tolerance, requireSameClock: false, token) ||
            !HasCertifiedTwoOwnerTrims(candidate, site.SecondExtension, tolerance, requireSameClock: false, token))
            return false;
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId replacement)
        {
            var source = body.GetEdge(id);
            if (body.ClosestPointOnEdge(id, vertices[replacement.Index].Point, 0) is not
                    { EdgeParameter: { } station, Distance: var distance } ||
                !(distance <= site.Roundoff && source.Interval.Min < station && station < source.Interval.Max))
                return false;

            edges[id.Index] = source.StartVertex == site.FarCorner
                ? source with { Interval = new(station, source.Interval.Max), StartVertex = replacement }
                : source with { Interval = new(source.Interval.Min, station), EndVertex = replacement };
            return true;
        }

        bool Rewrite(BrepFaceId owner, BrepEdgeId inserted)
        {
            var face = faces[owner.Index];
            var loop = face.Loops[0];
            var kept = new List<BrepEdgeUse>();
            foreach (var use in body.GetLoop(loop).Edges)
            {
                if (retired.Contains(use.Edge))
                    continue;
                if (use.Edge == site.Far.FirstEdge || use.Edge == site.Far.SecondEdge)
                {
                    var window = edges[use.Edge.Index].Interval;
                    var source = use.ParameterCurve is BoundedUvCurve trim ? trim.Source : use.ParameterCurve;
                    if (!(source.DomainStart <= window.Min && window.Max <= source.DomainEnd))
                        return false;
                    kept.Add(use with { ParameterCurve = new BoundedUvCurve(source, window) });
                }
                else
                    kept.Add(use);
            }

            var boundary = new List<BrepEdgeUse>(kept.Count + 1);
            var found = false;
            for (var i = 0; i < kept.Count; i++)
            {
                var use = kept[i];
                boundary.Add(use);
                var tail = Endpoint(use, end: true);
                var head = Endpoint(kept[(i + 1) % kept.Count], end: false);
                if (tail == head)
                    continue;
                var edge = edges[inserted.Index];
                if (found || !(edge.StartVertex == tail && edge.EndVertex == head ||
                               edge.EndVertex == tail && edge.StartVertex == head))
                    return false;
                boundary.Add(new(inserted, edge.EndVertex == tail, ProjectPlane(face, edge)));
                found = true;
            }

            if (!found || boundary.Count < 3)
                return false;
            loops[loop.Index] = new(boundary.ToArray());
            return true;
        }

        BrepVertexId? Endpoint(BrepEdgeUse use, bool end) =>
            end != use.IsReversed ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;
    }
}
