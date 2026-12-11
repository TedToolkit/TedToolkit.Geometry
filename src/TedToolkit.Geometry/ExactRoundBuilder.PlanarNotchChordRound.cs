// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the orthogonal chord preparation of blend/fillet_executive/session.rs
// and the planar cap contacts in rounds_meet_a_chord_round_at_a_chamfered_notch.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record PlanarNotchChordSite(PlanarTaperFace XWall, PlanarTaperFace YWall, PlanarTaperFace Bevel,
        PlanarTaperFace Floor, PlanarTaperCap Roof, BrepVertexId Low, BrepVertexId High, BrepEdgeId BevelSide,
        BrepEdgeId FloorSide, BrepEdgeId Extension, Point3d Origin, Point3d Top, Vector3d X, Vector3d Y, Vector3d Axis,
        double Roundoff);

    internal static bool TryRoundPlanarNotchChordStock(Brep body, BrepEdgeId guide, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace)
    {
        result = null;
        roundFace = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (10, 22, 14, 10))
            return false;
        try
        {
            if (!TryReadPlanarNotchChord(body, guide, radius, tolerance, token, out var site) ||
                !TryAssemblePlanarNotchChord(body, guide, site, radius, tolerance, token, out result))
                return false;
            token.ThrowIfCancellationRequested();
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadPlanarNotchChord(Brep body, BrepEdgeId guide, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PlanarNotchChordSite? site)
    {
        site = null;
        if (!TryReadTaperFaces(body, tolerance, out var faces) ||
            body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face ||
            body.GetEdge(guide) is not { StartVertex: { } low, EndVertex: { } high, CurveLabel: null, MassAttribute: null })
            return false;
        int Degree(BrepVertexId vertex) => body.Edges.ToArray().Count(edge => edge.StartVertex == vertex || edge.EndVertex == vertex);
        if (Degree(low) != 4)
            (low, high) = (high, low);
        if (Degree(low) != 4 || Degree(high) != 3 ||
            body.GetVertex(low).MassAttribute is not null || body.GetVertex(high).MassAttribute is not null)
            return false;

        var origin = body.GetVertex(low).Point;
        var top = body.GetVertex(high).Point;
        var scale = Math.Max(1, body.Vertices.ToArray().Max(v => Math.Max(v.Point.MaximumMagnitude, v.Point.OffsetFrom(origin).Length)));
        var roundoff = scale * CertifiedGeometry.Gamma(256);
        var room = 8 * tolerance;
        if (!(roundoff <= Math.Min(body.Tolerance, tolerance) / 16 && radius > room) ||
            !top.OffsetFrom(origin).TryGetLengthAndDirection(out var height, out var axis) || height - radius <= room)
            return false;

        var (first, second) = (faces[a.Face.Index], faces[b.Face.Index]);
        if (Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
            Math.Abs(first.Inward.Dot(axis)) > AngularRoundoff || Math.Abs(second.Inward.Dot(axis)) > AngularRoundoff ||
            FindIncident(first, low) is not { } firstEdge || FindIncident(second, low) is not { } secondEdge ||
            OtherOwner(firstEdge, first.Id) is not { } firstCap || OtherOwner(secondEdge, second.Id) is not { } secondCap)
            return false;
        if (firstCap.Inward.Dot(axis) > secondCap.Inward.Dot(axis))
            (first, second, firstEdge, secondEdge, firstCap, secondCap) = (second, first, secondEdge, firstEdge, secondCap, firstCap);

        var x = first.Inward.Scale(-1);
        var y = second.Inward.Scale(-1);
        if (!axis.Subtract(y).TryNormalizeDirection(out var bevelInward) ||
            bevelInward.Subtract(firstCap.Inward).Length > AngularRoundoff ||
            secondCap.Inward.Subtract(axis).Length > AngularRoundoff ||
            !TryReadPlanarRoundCap(body, faces, first, second, guide, high, out var roof) ||
            roof.Face.Inward.Subtract(axis).Length > AngularRoundoff ||
            new[] { first.Id, second.Id, firstCap.Id, secondCap.Id, roof.Face.Id }.Distinct().Count() != 5 ||
            FindIncident(secondCap, low, secondEdge) is not { } extension ||
            OtherOwner(extension, secondCap.Id)?.Id != firstCap.Id ||
            body.GetEdge(extension) is not { Curve: LineSegment3d, Interval.Min: 0, Interval.Max: 1, CurveLabel: null, MassAttribute: null })
            return false;

        if (!Leg(firstEdge, low, origin, y.Add(axis), radius) ||
            !Leg(secondEdge, low, origin, x, radius) ||
            !Leg(roof.FirstEdge, high, top, y, radius) ||
            !Leg(roof.SecondEdge, high, top, x, radius) ||
            !Leg(extension, low, origin, x.Scale(-1), 0))
            return false;

        var affected = new HashSet<BrepFaceId> { first.Id, second.Id, firstCap.Id, secondCap.Id, roof.Face.Id };
        foreach (var face in faces)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetFace(face.Id) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null } entity ||
                (affected.Contains(face.Id) ? entity.MassAttribute is not null : !ClearsAddedPrism(face)))
                return false;
        }

        if (firstCap.Corners.Any(p => p.OffsetFrom(origin).Dot(x) > roundoff) ||
            secondCap.Corners.Any(p => p.OffsetFrom(origin).Dot(y) > roundoff))
            return false;
        // Midway under the original notch roof, the new quarter-square lies
        // in the existing exterior. The original planar boundary clears its prism.
        var witness = origin.Along(x, radius / 8).Along(y, radius / 8).Along(axis, height / 2);
        if (body.ClassifyPoint(witness, includeBoundary: false, tolerance: tolerance, bodyTolerance: tolerance).Region is not { } outside ||
            !body.GetRegion(outside).IsExterior)
            return false;
        for (var i = 0; i < body.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: false, token))
                return false;
        if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        site = new(first, second, firstCap, secondCap, roof, low, high, firstEdge, secondEdge, extension, origin, top, x, y, axis, roundoff);
        return true;

        bool ClearsAddedPrism(PlanarTaperFace face)
        {
            var local = Array.ConvertAll(face.Corners, p => p.OffsetFrom(origin));
            return Outside(x, radius) || Outside(y, radius) || Outside(axis, height);

            bool Outside(Vector3d direction, double maximum) =>
                local.All(p => p.Dot(direction) < -room) || local.All(p => p.Dot(direction) > maximum + room);
        }

        BrepEdgeId? FindIncident(PlanarTaperFace face, BrepVertexId vertex, BrepEdgeId? skip = null)
        {
            BrepEdgeId? found = null;
            foreach (var use in face.Uses)
                if (use.Edge != guide && use.Edge != skip && OtherVertex(use.Edge, vertex) is not null)
                {
                    if (found.HasValue)
                        return null;
                    found = use.Edge;
                }
            return found;
        }

        BrepVertexId? OtherVertex(BrepEdgeId id, BrepVertexId at)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == at ? edge.EndVertex : edge.EndVertex == at ? edge.StartVertex : null;
        }

        PlanarTaperFace? OtherOwner(BrepEdgeId id, BrepFaceId owner)
        {
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var firstUse, var secondUse] || firstUse.Face == secondUse.Face ||
                firstUse.Face != owner && secondUse.Face != owner)
                return null;
            return faces[(firstUse.Face == owner ? secondUse.Face : firstUse.Face).Index];
        }

        bool Leg(BrepEdgeId id, BrepVertexId at, Point3d point, Vector3d vector, double reach)
        {
            if (OtherVertex(id, at) is not { } end)
                return false;
            var delta = body.GetVertex(end).Point.OffsetFrom(point);
            var length = delta.Dot(vector) / vector.LengthSquared;
            return length - reach > room && delta.Subtract(vector.Scale(length)).Length <= roundoff;
        }
    }

    private static bool TryAssemblePlanarNotchChord(Brep body, BrepEdgeId guide, PlanarNotchChordSite site,
        double radius, double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var lowY = site.Origin.Along(site.Y, radius).Along(site.Axis, radius);
        var lowX = site.Origin.Along(site.X, radius);
        var highY = site.Top.Along(site.Y, radius);
        var highX = site.Top.Along(site.X, radius);
        var centre = site.Origin.Along(site.X, radius).Along(site.Y, radius);
        var highCentre = site.Top.Along(site.X, radius).Along(site.Y, radius);
        if (!Frame3d.TryCreateOrthonormal(centre, site.X.Scale(-1), site.Axis.Cross(site.X.Scale(-1)), out var cylinder) ||
            !Frame3d.TryCreateOrthonormal(highCentre, site.X.Scale(-1), site.Y.Scale(-1), out var circle) ||
            !Frame3d.TryCreateOrthonormal(centre.Along(site.Axis, radius), site.X.Scale(-1), site.Y.Add(site.Axis).Scale(-1), out var ellipse))
            return false;
        var weight = Math.Sqrt(.5);
        var surface = new BSplineSurface(1, 2, [lowY, site.Origin, lowX, highY, site.Top, highX],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, weight, 1, 1, weight, 1]);
        if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder, radius)))
            return false;

        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        var rightLow = new BrepVertexId(body.Vertices.Length);
        var rightHigh = new BrepVertexId(body.Vertices.Length + 1);
        vertices[site.Low.Index] = new(lowY);
        vertices[site.High.Index] = new(highY);
        vertices[rightLow.Index] = new(lowX);
        vertices[rightHigh.Index] = new(highX);

        var right = new BrepEdgeId(body.Edges.Length);
        var bottom = new BrepEdgeId(body.Edges.Length + 1);
        var top = new BrepEdgeId(body.Edges.Length + 2);
        var round = new BrepFaceId(body.Faces.Length);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        var forward = body.GetEdge(guide).StartVertex == site.Low;
        edges[guide.Index] = Rail(surface.CreateIsoCurveAtV(0), site.Low, site.High);
        edges[right.Index] = Rail(surface.CreateIsoCurveAtV(1), rightLow, rightHigh);
        edges[bottom.Index] = new(surface.CreateIsoCurveAtU(0), new(0, 1), site.Low, rightLow)
        {
            CurveLabel = new Ellipse3d(ellipse, radius, radius * Math.Sqrt(2)),
        };
        edges[top.Index] = new(surface.CreateIsoCurveAtU(1), new(0, 1), site.High, rightHigh)
        {
            CurveLabel = new Circle3d(circle, radius),
        };

        var clipped = new HashSet<BrepEdgeId> { site.BevelSide, site.FloorSide, site.Roof.FirstEdge, site.Roof.SecondEdge };
        if (clipped.Count != 4 ||
            !Clip(site.BevelSide, site.Low, site.Low) || !Clip(site.FloorSide, site.Low, rightLow) ||
            !Clip(site.Roof.FirstEdge, site.High, site.High) || !Clip(site.Roof.SecondEdge, site.High, rightHigh) ||
            !Extend(site.Extension, rightLow))
            return false;

        var faces = new BrepFace[body.Faces.Length + 1];
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Faces.CopyTo(faces);
        body.Loops.CopyTo(loops);
        var originalBevel = faces[site.Bevel.Id.Index];
        var bevelPlane = originalBevel.Plane!;
        var originalBounds = originalBevel.ModeledDomain ?? originalBevel.Surface.ActiveSurfaceBounds;
        var bounds = originalBounds;
        if (!bevelPlane.AxisU.TryNormalizeDirection(out var bevelU) || !bevelPlane.AxisV.TryNormalizeDirection(out var bevelV) ||
            Math.Abs(bevelU.Dot(bevelV)) > AngularRoundoff)
            return false;
        var bottomForm = (BSplineCurve)edges[bottom.Index].Curve;
        foreach (var p in bottomForm.ControlPoints)
        {
            if (Math.Abs(p.OffsetFrom(bevelPlane.Origin).Dot(bevelPlane.Normal)) > site.Roundoff)
                return false;
            bounds = bounds.Include(bevelPlane.GetParameters(p));
        }
        // The newly enlarged chart sides need room for the arithmetic enclosure
        // of the original edge clocks lifted onto this same affine plane.
        var padU = Math.BitIncrement(site.Roundoff / bevelPlane.AxisU.Length);
        var padV = Math.BitIncrement(site.Roundoff / bevelPlane.AxisV.Length);
        bounds = new(
            bounds.Min.X < originalBounds.Min.X ? Math.BitDecrement(bounds.Min.X - padU) : originalBounds.Min.X,
            bounds.Min.Y < originalBounds.Min.Y ? Math.BitDecrement(bounds.Min.Y - padV) : originalBounds.Min.Y,
            bounds.Max.X > originalBounds.Max.X ? Math.BitIncrement(bounds.Max.X + padU) : originalBounds.Max.X,
            bounds.Max.Y > originalBounds.Max.Y ? Math.BitIncrement(bounds.Max.Y + padV) : originalBounds.Max.Y);
        faces[site.Bevel.Id.Index] = new BrepFace(bevelPlane, bounds, originalBevel.Loops.ToArray(),
            originalBevel.FirstSideIsReversed, originalBevel.MassAttribute).WithTolerance(originalBevel.Tolerance);

        if (!Rewrite(site.XWall.Id, substitute: guide) || !Rewrite(site.YWall.Id, substitute: right) ||
            !Rewrite(site.Bevel.Id, insert: bottom) || !Rewrite(site.Roof.Face.Id, insert: top) || !Rewrite(site.Floor.Id))
            return false;

        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            new(guide, !forward, UvLine(forward ? new(0, 0, 0) : new(1, 0, 0), forward ? new(1, 0, 0) : new(0, 0, 0))),
            new(top, false, UvLine(new(1, 0, 0), new(1, 1, 0))),
            new(right, forward, UvLine(forward ? new(0, 1, 0) : new(1, 1, 0), forward ? new(1, 1, 0) : new(0, 1, 0))),
            new(bottom, true, UvLine(new(0, 0, 0), new(0, 1, 0))),
        });

        var shells = body.Shells.ToArray();
        bool? material = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = Direction(shell, site.XWall.Id, guide) == !forward;
            if (Direction(shell, site.YWall.Id, right) == (reverse ^ forward) ||
                Direction(shell, site.Bevel.Id, bottom) == !reverse ||
                Direction(shell, site.Roof.Face.Id, top) == reverse)
                return false;
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(round, reverse)], shell.WireEdges.ToArray(), shell.Vertex);
            if (!body.GetRegion(shell.Region).IsVoid)
                material = reverse;
        }
        if (material is not { } inward)
            return false;
        faces[round.Index] = new(surface, [roundLoop], inward, surfaceLabel: new CylinderFaceLabel(cylinder, radius));

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == guide || body.GetAuthoredRadialUses(i) is not { } held)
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
        if (!TryCoverTaperedWedgeRoundoff(candidate, [site.Low, site.High, rightLow, rightHigh], site.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in clipped.Concat([guide, right, bottom, top, site.Extension]))
            if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                return false;
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId previous, BrepVertexId replacement)
        {
            var original = body.GetEdge(id);
            var contact = vertices[replacement.Index].Point;
            if (body.ClosestPointOnEdge(id, contact, 0) is not { EdgeParameter: { } at, Distance: var gap } ||
                !(gap <= site.Roundoff && original.Interval.Min < at && at < original.Interval.Max))
                return false;
            edges[id.Index] = original.StartVertex == previous
                ? original with { Interval = new(at, original.Interval.Max), StartVertex = replacement }
                : original with { Interval = new(original.Interval.Min, at), EndVertex = replacement };
            return true;
        }

        bool Extend(BrepEdgeId id, BrepVertexId replacement)
        {
            var original = body.GetEdge(id);
            if (original.Curve is not LineSegment3d line)
                return false;
            var direction = line.End.OffsetFrom(line.Start);
            var contact = vertices[replacement.Index].Point;
            var station = contact.OffsetFrom(line.Start).Dot(direction) / direction.LengthSquared;
            var start = original.StartVertex == site.Low;
            if (!(start ? station < 0 : station > 1) ||
                !Near(contact, line.Start.Along(direction, station), site.Roundoff))
                return false;
            var window = start ? new ParameterInterval(station, 1) : new(0, station);
            var form = new BSplineCurve(1, start ? [contact, line.End] : [line.Start, contact],
                [window.Min, window.Min, window.Max, window.Max]);
            if (!line.ToBSplineCurve().TryBoundCorrespondenceGap(original.Interval, form, original.Interval, out var movement,
                    cancellationToken: token) || movement > tolerance)
                return false;
            edges[id.Index] = start
                ? original with { Curve = form, Interval = window, StartVertex = replacement }
                : original with { Curve = form, Interval = window, EndVertex = replacement };
            return true;
        }

        bool Rewrite(BrepFaceId owner, BrepEdgeId? substitute = null, BrepEdgeId? insert = null)
        {
            token.ThrowIfCancellationRequested();
            var face = faces[owner.Index];
            var id = face.Loops[0];
            var uses = new List<BrepEdgeUse>();
            foreach (var trim in body.GetLoop(id).Edges)
            {
                if (trim.Edge == guide && substitute is { } rail)
                    uses.Add(new(rail, trim.IsReversed, ProjectNotchChordPlane(face, edges[rail.Index])));
                else if (trim.Edge == site.Extension)
                {
                    var restricted = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                    var source = BrepCurveGeometry.ReadExactAffineSpline(restricted, body.GetEdge(trim.Edge).Interval);
                    var extended = ProjectNotchChordPlane(face, edges[trim.Edge.Index]);
                    var old = body.GetEdge(trim.Edge).Interval;
                    if (source is null || !source.TryBoundCorrespondenceGap(old, extended, old, out var gap,
                            cancellationToken: token) || gap > tolerance)
                        return false;
                    uses.Add(trim with { ParameterCurve = extended });
                }
                else if (clipped.Contains(trim.Edge))
                {
                    var source = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                    var window = edges[trim.Edge.Index].Interval;
                    if (!(source.DomainStart <= window.Min && window.Max <= source.DomainEnd))
                        return false;
                    uses.Add(trim with { ParameterCurve = new BoundedUvCurve(source, window) });
                }
                else
                    uses.Add(trim);
            }

            var boundary = new List<BrepEdgeUse>(uses.Count + 1);
            var found = false;
            for (var i = 0; i < uses.Count; i++)
            {
                var use = uses[i];
                boundary.Add(use);
                var tail = Endpoint(use, end: true);
                var head = Endpoint(uses[(i + 1) % uses.Count], end: false);
                if (tail == head)
                    continue;
                if (found || insert is not { } missing)
                    return false;
                var edge = edges[missing.Index];
                if (!(edge.StartVertex == tail && edge.EndVertex == head || edge.EndVertex == tail && edge.StartVertex == head))
                    return false;
                boundary.Add(new(missing, edge.EndVertex == tail, ProjectNotchChordPlane(face, edge)));
                found = true;
            }
            if (found != insert.HasValue || boundary.Count < 3)
                return false;
            loops[id.Index] = new(boundary.ToArray());
            return true;
        }

        BrepVertexId? Endpoint(BrepEdgeUse use, bool end) =>
            end != use.IsReversed ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;
        bool Direction(BrepShell shell, BrepFaceId owner, BrepEdgeId edge) =>
            shell.Faces.ToArray().Single(use => use.Face == owner).IsReversed ^
            loops[faces[owner.Index].Loops[0].Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;
        BrepEdge Rail(BSplineCurve form, BrepVertexId first, BrepVertexId last) =>
            forward ? new(form, new(0, 1), first, last) : new(form.Reverse(), new(0, 1), last, first);
        static BSplineCurve UvLine(Point3d first, Point3d last) => new(1, [first, last], [0, 0, 1, 1]);
    }

    private static BSplineCurve ProjectNotchChordPlane(BrepFace face, BrepEdge edge)
    {
        if (edge.Curve is not BSplineCurve form || face.Plane is not { } plane)
            return ProjectPlane(face, edge);
        var controls = Array.ConvertAll(form.ControlPoints.ToArray(), point =>
        {
            var uv = plane.GetParameters(point);
            return new Point3d(uv.X, uv.Y, 0);
        });
        return new(form.Degree, controls, form.Knots, form.Weights);
    }
}
