// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared section topology in blend/blend_corner/support_ball.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NotchBallBandEdges(BrepEdgeId Start, BrepEdgeId End, BrepEdgeId First, BrepEdgeId Second);
    private readonly record struct NotchBallTrimReplacement(BrepEdgeId Prior, BrepEdgeId Edge, BrepVertexId AtNewStart, ICurve3d? Trim = null);

    private static bool TryAssembleNotchBall(Brep body, NotchBallSite site, NotchBallPatches patches, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        token.ThrowIfCancellationRequested();
        var vertices = body.Vertices.ToArray().ToList();
        var edges = body.Edges.ToArray().ToList();
        var loops = body.Loops.ToArray().ToList();
        var faces = body.Faces.ToArray().ToList();
        var nextFace = faces.Count;

        var startFloor = AddAt(patches.FloorBevel, 0, 1, site.LeftEnd.Vertex);
        var startBevel = AddAt(patches.FloorBevel, 0, 0);
        var farFloor = AddAt(patches.FloorWall, 1, 0, site.RightEnd.Vertex);
        var farWall = AddAt(patches.FloorWall, 1, 1);
        var roofWall = AddAt(patches.Diagonal, 1, 1, site.RoofEnd.Vertex);
        var roofBevel = AddAt(patches.Diagonal, 1, 0);
        var sharedWall = AddAt(patches.Diagonal, 0, 1, site.Tangent);
        var sharedBevel = AddAt(patches.Diagonal, 0, 0);
        var sphereBevel = AddAt(patches.Ball, 0, 0);
        var sphereFloor = AddAt(patches.Ball, 0, 1);
        var sphereCylinder = AddAt(patches.Ball, 1, 1);
        var seamFloor = AddAt(patches.Torus, 1, 0);
        var seamWall = AddAt(patches.Torus, 1, 1, site.Corner);

        var floorBall = AddEdge(patches.Ball.CreateIsoCurveAtU(0), sphereBevel, sphereFloor);
        var ellipticBall = AddEdge(patches.Ball.CreateIsoCurveAtU(1), sphereBevel, sphereCylinder);
        var torusBall = AddEdge(patches.Ball.CreateIsoCurveAtV(1), sphereFloor, sphereCylinder);
        var wallTorus = AddEdge(patches.Torus.CreateIsoCurveAtU(1), seamFloor, seamWall);
        var tangent = AddEdge(patches.Elliptic.CreateIsoCurveAtU(0), sharedBevel, sharedWall);
        var floorBevelBand = new NotchBallBandEdges(
            AddEdge(patches.FloorBevel.CreateIsoCurveAtU(0), startBevel, startFloor), floorBall,
            AddEdge(patches.FloorBevel.CreateIsoCurveAtV(0), startBevel, sphereBevel, site.FloorBevel),
            AddEdge(patches.FloorBevel.CreateIsoCurveAtV(1), startFloor, sphereFloor));
        var floorWallBand = new NotchBallBandEdges(wallTorus,
            AddEdge(patches.FloorWall.CreateIsoCurveAtU(1), farFloor, farWall),
            AddEdge(patches.FloorWall.CreateIsoCurveAtV(0), seamFloor, farFloor),
            AddEdge(patches.FloorWall.CreateIsoCurveAtV(1), seamWall, farWall, site.FloorWall));
        var diagonalBand = new NotchBallBandEdges(tangent,
            AddEdge(patches.Diagonal.CreateIsoCurveAtU(1), roofBevel, roofWall),
            AddEdge(patches.Diagonal.CreateIsoCurveAtV(0), sharedBevel, roofBevel, site.Diagonal),
            AddEdge(patches.Diagonal.CreateIsoCurveAtV(1), sharedWall, roofWall));
        var elliptic = new NotchBallBandEdges(tangent, ellipticBall,
            AddEdge(patches.Elliptic.CreateIsoCurveAtV(0), sharedBevel, sphereBevel, site.Ellipse),
            AddEdge(patches.Elliptic.CreateIsoCurveAtV(1), sharedWall, sphereCylinder));
        var torus = new NotchBallBandEdges(torusBall, wallTorus,
            AddEdge(patches.Torus.CreateIsoCurveAtV(0), sphereFloor, seamFloor),
            AddEdge(patches.Torus.CreateIsoCurveAtV(1), sphereCylinder, seamWall));

        var clipped = new HashSet<BrepEdgeId>();
        if (!Clip(site.LeftEnd.First, site.LeftEnd.Vertex, startFloor) ||
            !Clip(site.LeftEnd.Second, site.LeftEnd.Vertex, startBevel) ||
            !Clip(site.RightEnd.First, site.RightEnd.Vertex, farFloor) ||
            !Clip(site.RightEnd.Second, site.RightEnd.Vertex, farWall) ||
            !Clip(site.RoofEnd.First, site.RoofEnd.Vertex, roofBevel) ||
            !Clip(site.RoofEnd.Second, site.RoofEnd.Vertex, roofWall) ||
            !Clip(site.LeftSeam, site.Tangent, sharedWall) || !Clip(site.RightSeam, site.Corner, seamWall) ||
            !Extend(site.RoofExtension, site.RoofEnd.Vertex, roofBevel))
            return false;

        if (!ExtendNotchBallRoof(faces[site.RoofEnd.Cap.Index], edges[diagonalBand.End.Index], site.Roundoff, out var roof))
            return false;
        faces[site.RoofEnd.Cap.Index] = roof;
        if (!Rewrite(site.Floor,
                [new(site.FloorBevel, floorBevelBand.Second, site.LeftEnd.Vertex), new(site.FloorWall, floorWallBand.First, site.Corner)],
                torus.First) ||
            !Rewrite(site.Bevel,
                [new(site.FloorBevel, floorBevelBand.First, site.LeftEnd.Vertex), new(site.Diagonal, diagonalBand.First, site.Tangent),
                    new(site.Ellipse, elliptic.First, site.Tangent)]) ||
            !Rewrite(site.LeftWall, [new(site.Diagonal, diagonalBand.Second, site.Tangent)]) ||
            !Rewrite(site.RightWall, [new(site.FloorWall, floorWallBand.Second, site.Corner)]) ||
            !Rewrite(site.Cylinder, [new(site.Ellipse, elliptic.Second, site.Tangent, patches.CylinderEllipticTrim)],
                torus.Second, patches.CylinderTorusTrim) ||
            !Rewrite(site.LeftEnd.Cap, [], floorBevelBand.Start) ||
            !Rewrite(site.RightEnd.Cap, [], floorWallBand.End) ||
            !Rewrite(site.RoofEnd.Cap, [], diagonalBand.End) ||
            !Rewrite(site.FarSide, []))
            return false;

        AddBand(patches.FloorBevel, patches.FloorBevelLabel, floorBevelBand);
        AddBand(patches.FloorWall, patches.FloorWallLabel, floorWallBand);
        AddBand(patches.Diagonal, patches.DiagonalLabel, diagonalBand);
        AddBand(patches.Elliptic, null, elliptic);
        AddBand(patches.Torus, patches.TorusLabel, torus);
        var sphereLoop = new BrepLoopId(loops.Count);
        loops.Add(new BrepLoop(new BrepTrim[]
        {
            new(null, sphereBevel, false, Uv(new(0, 0, 0), new(1, 0, 0), new(0, 1))),
            new(ellipticBall, null, false, Uv(new(1, 0, 0), new(1, 1, 0), edges[ellipticBall.Index].Interval)),
            new(torusBall, null, true, Uv(new(0, 1, 0), new(1, 1, 0), edges[torusBall.Index].Interval)),
            new(floorBall, null, true, Uv(new(0, 0, 0), new(0, 1, 0), edges[floorBall.Index].Interval)),
        }));
        faces.Add(new(patches.Ball, [sphereLoop], firstSideIsReversed: false, surfaceLabel: patches.BallLabel));
        var loopArray = loops.ToArray();
        var faceArray = faces.ToArray();
        if ((faceArray.Length, loopArray.Length, edges.Count, vertices.Count) != (17, 17, 39, 24) ||
            !TryOrientNotchBallFaces(body, nextFace, faceArray, loopArray, edges.Count, token, out var shells))
            return false;

        var edgeArray = edges.ToArray();
        var radials = new BrepEdgeUseReference[]?[edgeArray.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == site.FloorBevel || id == site.FloorWall || id == site.Diagonal || id == site.Ellipse ||
                body.GetAuthoredRadialUses(i) is not { } prior)
                continue;
            radials[i] = Array.ConvertAll(prior, use =>
            {
                var loop = loopArray[faceArray[use.Face.Index].Loops[use.LoopIndex].Index];
                var slot = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j).Edge == id &&
                    loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = slot };
            });
        }
        var regions = body.Regions.ToArray();
        var rebuilt = new Brep(vertices.ToArray(), edgeArray, loopArray, faceArray, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        BrepVertexId[] newVertices = [startFloor, startBevel, farFloor, farWall, roofWall, roofBevel, sharedWall, sharedBevel,
            sphereBevel, sphereFloor, sphereCylinder, seamFloor, seamWall];
        if (!TryCoverTaperedWedgeRoundoff(rebuilt, newVertices, site.Roundoff, out var covered))
            return false;
        rebuilt = new Brep(covered, edgeArray, loopArray, faceArray, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (rebuilt.GetMaterialCensus() != (1, 0) || !rebuilt.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !rebuilt.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        for (var i = 0; i < edgeArray.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edited = i >= body.Edges.Length || clipped.Contains(id) || id == site.RoofExtension ||
                id == site.FloorBevel || id == site.FloorWall || id == site.Diagonal || id == site.Ellipse;
            if (edited && !HasCertifiedTwoOwnerTrims(rebuilt, id, tolerance, requireSameClock: true, token))
                return false;
        }
        token.ThrowIfCancellationRequested();
        result = rebuilt;
        return true;

        BrepVertexId AddAt(BSplineSurface surface, double u, double v, BrepVertexId? replace = null)
        {
            var point = surface.Evaluate(u, v);
            if (replace is { } reused)
            {
                vertices[reused.Index] = new(point);
                return reused;
            }
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point));
            return id;
        }

        BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId first, BrepVertexId second, BrepEdgeId? replace = null)
        {
            var edge = new BrepEdge(curve, new(curve.DomainStart, curve.DomainEnd), first, second);
            if (replace is { } reused)
            {
                edges[reused.Index] = edge;
                return reused;
            }
            var id = new BrepEdgeId(edges.Count);
            edges.Add(edge);
            return id;
        }

        bool Clip(BrepEdgeId id, BrepVertexId original, BrepVertexId replacement)
        {
            token.ThrowIfCancellationRequested();
            var edge = body.GetEdge(id);
            var point = vertices[replacement.Index].Point;
            if (!clipped.Add(id) || body.ClosestPointOnEdge(id, point, 0) is not { Distance: var fit, EdgeParameter: { } station } ||
                !(fit <= site.Roundoff && edge.Interval.Min < station && station < edge.Interval.Max))
                return false;
            if (edge.StartVertex == original)
                edges[id.Index] = edge with { StartVertex = replacement, Interval = new(station, edge.Interval.Max) };
            else if (edge.EndVertex == original)
                edges[id.Index] = edge with { EndVertex = replacement, Interval = new(edge.Interval.Min, station) };
            else
                return false;
            return true;
        }

        bool Extend(BrepEdgeId id, BrepVertexId original, BrepVertexId replacement)
        {
            var source = body.GetEdge(id);
            if (source is not { Curve: LineSegment3d line, Interval.Min: 0, Interval.Max: 1 })
                return false;
            var vector = line.End.OffsetFrom(line.Start);
            var contact = vertices[replacement.Index].Point;
            var station = contact.OffsetFrom(line.Start).Dot(vector) / vector.LengthSquared;
            var start = source.StartVertex == original;
            if (!(start ? station < 0 : source.EndVertex == original && station > 1) ||
                !Near(contact, line.Start.Along(vector, station), site.Roundoff))
                return false;
            var range = start ? new ParameterInterval(station, 1) : new(0, station);
            var form = new BSplineCurve(1, start ? [contact, line.End] : [line.Start, contact],
                [range.Min, range.Min, range.Max, range.Max]);
            if (!line.ToBSplineCurve().TryBoundCorrespondenceGap(source.Interval, form, source.Interval, out var gap,
                    cancellationToken: token) || gap > tolerance)
                return false;
            edges[id.Index] = start
                ? source with { Curve = form, Interval = range, StartVertex = replacement }
                : source with { Curve = form, Interval = range, EndVertex = replacement };
            return true;
        }

        bool Rewrite(BrepFaceId owner, NotchBallTrimReplacement[] replacements, BrepEdgeId? insert = null, ICurve3d? insertUv = null)
        {
            token.ThrowIfCancellationRequested();
            var face = faces[owner.Index];
            var id = face.Loops[0];
            var uses = new List<BrepEdgeUse>();
            var remaining = replacements.Length;
            foreach (var use in body.GetLoop(id).Edges)
            {
                var slot = Array.FindIndex(replacements, replacement => replacement.Prior == use.Edge);
                if (slot >= 0)
                {
                    var item = replacements[slot];
                    var reverse = use.IsReversed ^ (body.GetEdge(use.Edge).StartVertex != item.AtNewStart);
                    uses.Add(new(item.Edge, reverse, item.Trim ?? ProjectNotchChordPlane(face, edges[item.Edge.Index])));
                    remaining--;
                }
                else if (clipped.Contains(use.Edge))
                {
                    var window = edges[use.Edge.Index].Interval;
                    var source = use.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : use.ParameterCurve;
                    if (!(source.DomainStart <= window.Min && window.Max <= source.DomainEnd))
                        return false;
                    uses.Add(use with { ParameterCurve = new BoundedUvCurve(source, window) });
                }
                else if (use.Edge == site.RoofExtension)
                {
                    var window = body.GetEdge(use.Edge).Interval;
                    var source = BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, window);
                    var next = ProjectNotchChordPlane(face, edges[use.Edge.Index]);
                    if (source is null || !source.TryBoundCorrespondenceGap(window, next, window, out var gap,
                            cancellationToken: token) || gap > tolerance)
                        return false;
                    uses.Add(use with { ParameterCurve = next });
                }
                else
                    uses.Add(use);
            }
            if (remaining != 0)
                return false;

            var boundary = new List<BrepEdgeUse>(uses.Count + 1);
            var added = false;
            for (var i = 0; i < uses.Count; i++)
            {
                var use = uses[i];
                boundary.Add(use);
                var tail = Endpoint(use, end: true);
                var head = Endpoint(uses[(i + 1) % uses.Count], end: false);
                if (tail == head)
                    continue;
                if (added || insert is not { } missing)
                    return false;
                var edge = edges[missing.Index];
                if (!(edge.StartVertex == tail && edge.EndVertex == head || edge.EndVertex == tail && edge.StartVertex == head))
                    return false;
                boundary.Add(new(missing, edge.EndVertex == tail, insertUv ?? ProjectNotchChordPlane(face, edge)));
                added = true;
            }
            if (added != insert.HasValue || boundary.Count < 3)
                return false;
            loops[id.Index] = new(boundary.ToArray());
            return true;
        }

        void AddBand(BSplineSurface surface, IBrepFaceLabel? label, NotchBallBandEdges boundary)
        {
            var domain = surface.ActiveSurfaceBounds;
            var a = domain.Min.X;
            var b = domain.Max.X;
            var c = domain.Min.Y;
            var d = domain.Max.Y;
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new BrepLoop(new BrepEdgeUse[]
            {
                BandTrim(boundary.First, false, new(a, c, 0), new(b, c, 0)),
                BandTrim(boundary.End, false, new(b, c, 0), new(b, d, 0)),
                BandTrim(boundary.Second, true, new(a, d, 0), new(b, d, 0)),
                BandTrim(boundary.Start, true, new(a, c, 0), new(a, d, 0)),
            }));
            faces.Add(new(surface, [loop], firstSideIsReversed: false, surfaceLabel: label));
        }

        BrepVertexId? Endpoint(BrepEdgeUse use, bool end) =>
            end != use.IsReversed ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;

        BrepEdgeUse BandTrim(BrepEdgeId edge, bool reverse, Point3d a, Point3d b) =>
            new(edge, reverse, Uv(a, b, edges[edge.Index].Interval));
        static BSplineCurve Uv(Point3d a, Point3d b, ParameterInterval range) =>
            new(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
    }

    private static bool ExtendNotchBallRoof(BrepFace original, BrepEdge section, double roundoff, [NotNullWhen(true)] out BrepFace? face)
    {
        face = null;
        if (original.Plane is not { } plane || section.Curve is not BSplineCurve curve ||
            !plane.AxisU.TryNormalizeDirection(out var axisU) || !plane.AxisV.TryNormalizeDirection(out var axisV) ||
            Math.Abs(axisU.Dot(axisV)) > AngularRoundoff)
            return false;
        var prior = original.ModeledDomain ?? original.Surface.ActiveSurfaceBounds;
        var bounds = prior;
        foreach (var point in curve.ControlPoints)
        {
            if (Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) > roundoff)
                return false;
            bounds = bounds.Include(plane.GetParameters(point));
        }
        var u = roundoff / plane.AxisU.Length;
        var v = roundoff / plane.AxisV.Length;
        bounds = new(
            bounds.Min.X < prior.Min.X ? Math.BitDecrement(bounds.Min.X - u) : prior.Min.X,
            bounds.Min.Y < prior.Min.Y ? Math.BitDecrement(bounds.Min.Y - v) : prior.Min.Y,
            bounds.Max.X > prior.Max.X ? Math.BitIncrement(bounds.Max.X + u) : prior.Max.X,
            bounds.Max.Y > prior.Max.Y ? Math.BitIncrement(bounds.Max.Y + v) : prior.Max.Y);
        face = new BrepFace(plane, bounds, original.Loops.ToArray(), original.FirstSideIsReversed, original.MassAttribute)
            .WithTolerance(original.Tolerance);
        return true;
    }

    private static bool TryOrientNotchBallFaces(Brep body, int existingFaces, BrepFace[] faces, BrepLoop[] loops, int edgeCount,
        CancellationToken token, out BrepShell[] shells)
    {
        shells = body.Shells.ToArray();
        var occurrences = new List<(int Face, bool Reverse)>[edgeCount];
        for (var i = 0; i < occurrences.Length; i++)
            occurrences[i] = new(2);
        for (var i = 0; i < faces.Length; i++)
            foreach (var loop in faces[i].Loops)
                foreach (var use in loops[loop.Index].Edges)
                    occurrences[use.Edge.Index].Add((i, use.IsReversed));
        if (occurrences.Any(uses => uses.Count != 2 || uses[0].Face == uses[1].Face))
            return false;
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = shells[i];
            var sides = new bool?[faces.Length];
            foreach (var side in shell.Faces)
                sides[side.Face.Index] = side.IsReversed;
            for (var pass = existingFaces; pass < faces.Length; pass++)
                foreach (var pair in occurrences)
                {
                    var (a, ra) = pair[0];
                    var (b, rb) = pair[1];
                    if (sides[a] is { } sa)
                    {
                        var other = !(sa ^ ra ^ rb);
                        if (sides[b] is { } sb && sb != other)
                            return false;
                        sides[b] = other;
                    }
                    else if (sides[b] is { } sb)
                        sides[a] = !(sb ^ ra ^ rb);
                }

            var additions = new BrepFaceUse[faces.Length - existingFaces];
            var material = !body.GetRegion(shell.Region).IsVoid;
            for (var j = existingFaces; j < faces.Length; j++)
            {
                if (sides[j] is not { } reverse)
                    return false;
                additions[j - existingFaces] = new(new(j), reverse);
                if (material)
                    faces[j] = faces[j].WithLoops(faces[j].Loops.ToArray(), reverse);
            }
            shells[i] = new(shell.Region, [.. shell.Faces, .. additions], shell.WireEdges.ToArray(), shell.Vertex);
        }
        return true;
    }
}
