// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the capped-cylinder rim draft in solidcore-offset/src/offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Body, int[][] Faces, int[][] Edges)? TryDraftCylinderRim(
        IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface> drafts, double tolerance, CancellationToken cancellationToken)
    {
        if (drafts.Count != 1 || _faces.Length is < 4 or > 5)
            return null;
        var (flat, draft) = drafts.Single();
        if (draft.Support is not PlanarSurface3d moved || ReadJoinPlane(GetFace(flat)) is not { } original)
            return null;

        var sides = ReadOutwardSides();
        var flatNormal = draft.UsesOutwardNormal ? original.Normal : original.Normal.Scale(-1);
        var cutNormal = draft.UsesOutwardNormal ? moved.Normal : moved.Normal.Scale(-1);
        var caps = new List<(BrepFaceId Face, PlanarSurface3d Plane)>(2);
        var walls = new List<(BrepFaceId Face, CylinderFaceLabel Wall)>(2);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = GetFace(id);
            if (face.Loops.Length != 1 || sides[i] is null || face.DraftedSurface is not null || face.NativeScrewProvenance is not null)
                return null;
            if (id == flat)
                continue;
            if (face is { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null, ProceduralSweep: null })
            {
                if (!(cylinder.Radius > 0 && double.IsFinite(cylinder.Radius)) ||
                    !face.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                    return null;
                walls.Add((id, cylinder));
            }
            else if (ReadJoinPlane(face) is { } plane)
                caps.Add((id, plane));
            else
                return null;
        }

        if (caps.Count != 2 || walls.Count is < 1 or > 2)
            return null;
        var reference = walls[0].Wall;
        var axis = reference.Frame.ZAxis;
        var first = caps[0].Plane.Origin.OffsetFrom(reference.Frame.Origin).Dot(axis);
        var second = caps[1].Plane.Origin.OffsetFrom(reference.Frame.Origin).Dot(axis);
        var height = Math.Abs(second - first);
        var radius = reference.Radius;
        if (!(height > tolerance && double.IsFinite(height) && radius > tolerance && double.IsFinite(radius)))
            return null;
        var size = Math.Max(height, radius);
        bool Parallel(Vector3d a, Vector3d b) => a.Cross(b).Length * size <= tolerance;
        Vector3d Outward((BrepFaceId Face, PlanarSurface3d Plane) cap) =>
            sides[cap.Face.Index] == true ? cap.Plane.Normal.Scale(-1) : cap.Plane.Normal;

        if (!Parallel(caps[0].Plane.Normal, axis) || !Parallel(caps[1].Plane.Normal, axis) ||
            Outward(caps[0]).Dot(Outward(caps[1])) >= 0 ||
            Math.Abs(flatNormal.Dot(axis)) * size > tolerance)
            return null;
        foreach (var (_, wall) in walls)
            if (!Parallel(axis, wall.Frame.ZAxis) || Math.Abs(wall.Radius - radius) > tolerance ||
                wall.Frame.Origin.OffsetFrom(reference.Frame.Origin).Cross(axis).Length > tolerance)
                return null;

        var flatEdges = GetFaceEdgeIds(flat).ToArray();
        if (flatEdges.Length != 4)
            return null;
        var firstCapEdges = GetFaceEdgeIds(caps[0].Face).ToArray();
        var secondCapEdges = GetFaceEdgeIds(caps[1].Face).ToArray();
        var chords0 = firstCapEdges.Intersect(flatEdges).ToArray();
        var chords1 = secondCapEdges.Intersect(flatEdges).ToArray();
        if (firstCapEdges.Length != walls.Count + 1 || secondCapEdges.Length != walls.Count + 1 ||
            chords0 is not [var chord0] || chords1 is not [var chord1] ||
            walls.Any(wall => GetFaceEdgeIds(wall.Face).Length != 4))
            return null;
        if (!DraftRimCapUsesCylinderWalls(firstCapEdges, caps[0].Face, chord0, walls) ||
            !DraftRimCapUsesCylinderWalls(secondCapEdges, caps[1].Face, chord1, walls))
            return null;
        var cut = new Plane3d(moved.Origin, cutNormal);
        var firstNeutral = DraftRimChordOnPlane(chord0, cut, tolerance);
        var secondNeutral = DraftRimChordOnPlane(chord1, cut, tolerance);
        if (firstNeutral == secondNeutral)
            return null;

        var neutral = firstNeutral ? caps[0].Face : caps[1].Face;
        var away = firstNeutral ? caps[1].Face : caps[0].Face;
        var neutralStation = firstNeutral ? first : second;
        var awayStation = firstNeutral ? second : first;
        var chord = firstNeutral ? chord0 : chord1;
        var origin = reference.Frame.Origin.Along(axis, awayStation);
        var direction = axis.Scale(Math.CopySign(1, neutralStation - awayStation));
        var cosine = cutNormal.Dot(direction);
        if (!(cosine > 1e-12))
            return null;

        // The flat must cut the capped stock; the neutral chord cannot be an axial-tangent contact.
        var radial = cutNormal.Subtract(direction.Scale(cosine));
        var stockReach = radius * radial.Length;
        var neutralCenter = origin.Along(direction, height);
        var neutralDistance = neutralCenter.OffsetFrom(cut.Origin).Dot(cutNormal);
        if (!(stockReach > tolerance && Math.Abs(neutralDistance) < stockReach - tolerance))
            return null;

        var seam = direction.Scale(flatNormal.Dot(direction)).Subtract(flatNormal);
        BrepEdgeId? oldSeam = null;
        if (walls.Count == 2)
        {
            var common = GetFaceEdgeIds(walls[0].Face).Intersect(GetFaceEdgeIds(walls[1].Face)).ToArray();
            if (common is not [var seamId] || GetEdge(seamId) is not { StartVertex: { } start, EndVertex: { } end })
                return null;
            var firstPoint = GetVertex(start).Point;
            var lastPoint = GetVertex(end).Point;
            var travel = lastPoint.OffsetFrom(firstPoint);
            if (travel.Cross(direction).Length > tolerance ||
                Math.Abs(Math.Abs(travel.Dot(direction)) - height) > tolerance)
                return null;
            var relative = firstPoint.OffsetFrom(origin);
            seam = relative.Subtract(direction.Scale(relative.Dot(direction)));
            if (Math.Abs(seam.Length - radius) > tolerance || flatNormal.Dot(seam) >= 0)
                return null;
            oldSeam = seamId;
        }
        if (!Frame3d.TryCreateOrthonormal(origin, seam, direction.Cross(seam), out var frame))
            return null;

        var stock = (walls.Count == 1 ? BrepPrimitives.CreateCylinder(frame, radius, height) :
            BrepPrimitives.CreateSplitDraftCylinder(frame, radius, height)).WithTolerance(tolerance);
        var tool = draft.UsesOutwardNormal ? moved : new PlanarSurface3d(moved.Origin, moved.AxisV, moved.AxisU);
        var window = Bounds2d.Empty;
        foreach (var corner in stock.GetBounds(modelTolerance: tolerance).GetCorners())
            window = window.Include(tool.GetParameters(corner));
        if (!window.IsBounded || window.Width <= tolerance || window.Height <= tolerance)
            return null;
        var halves = stock.SplitBody(tool, window.Expand(16 * tolerance), cancellationToken);
        if (halves is not { Negative: { } result } || ReferenceEquals(result, stock) ||
            result.Faces.Length != _faces.Length || !result.IsManifoldSolid)
            throw new InvalidOperationException("The drafted cylinder rim could not be closed.");

        var faceSources = new int[result._faces.Length][];
        var edgeSources = new int[result._edges.Length][];
        var faceUsed = new HashSet<BrepFaceId>();
        BrepFaceId? newNeutral = null;
        BrepFaceId? newAway = null;
        BrepFaceId? newDraft = null;
        for (var i = 0; i < result._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = result.GetFace(id);
            BrepFaceId source;
            if (ReadJoinPlane(face) is { } plane)
            {
                if (Parallel(plane.Normal, cutNormal) &&
                    Math.Abs(plane.Origin.OffsetFrom(cut.Origin).Dot(cutNormal)) <= tolerance)
                {
                    source = flat;
                    newDraft = id;
                }
                else if (Parallel(plane.Normal, direction))
                {
                    var level = plane.Origin.OffsetFrom(origin).Dot(direction);
                    if (Math.Abs(level) <= tolerance)
                    {
                        source = away;
                        newAway = id;
                    }
                    else if (Math.Abs(level - height) <= tolerance)
                    {
                        source = neutral;
                        newNeutral = id;
                    }
                    else
                        throw new InvalidOperationException("A rebuilt cylinder cap does not match its source.");
                }
                else
                    throw new InvalidOperationException("A rebuilt cylinder plane does not match its source.");
            }
            else if (face.SurfaceLabel is CylinderFaceLabel)
            {
                source = walls[0].Face;
                if (walls.Count == 2)
                {
                    if (!TryGetFaceInteriorPoint(walls[0].Face, out var firstWall) ||
                        !TryGetFaceInteriorPoint(walls[1].Face, out var secondWall) ||
                        !result.TryGetFaceInteriorPoint(id, out var sample))
                        throw new InvalidOperationException("The cylindrical wall origins could not be resolved.");
                    var a = firstWall.Point.OffsetFrom(origin).Dot(frame.YAxis);
                    var b = secondWall.Point.OffsetFrom(origin).Dot(frame.YAxis);
                    var s = sample.Point.OffsetFrom(origin).Dot(frame.YAxis);
                    if (Math.Abs(a) <= tolerance || Math.Abs(b) <= tolerance || Math.Abs(s) <= tolerance ||
                        Math.Sign(a) == Math.Sign(b))
                        throw new InvalidOperationException("The cylindrical wall origins could not be separated at the original seam.");
                    source = Math.Sign(a) == Math.Sign(s) ? walls[0].Face : walls[1].Face;
                }
            }
            else
                throw new InvalidOperationException("The drafted cylinder contains an unexpected support.");

            if (!faceUsed.Add(source))
                throw new InvalidOperationException("The drafted cylinder did not retain the input face origins.");
            faceSources[i] = [source.Index];
            var rebuilt = face.WithMassAttribute(_faces[source.Index].MassAttribute);
            result._faces[i] = source == flat ? rebuilt.WithDraftedSurface(draft) : rebuilt;
        }

        if (newNeutral is not { } cap || newAway is not { } otherCap || newDraft is not { } wallFace)
            throw new InvalidOperationException("The drafted cylinder did not preserve the neutral cap and flat face.");
        var newChord = result.GetFaceEdgeIds(cap).Intersect(result.GetFaceEdgeIds(wallFace)).ToArray();
        if (newChord is not [var rebuiltChord] || !DraftRimSameLineEnds(GetEdge(chord), result.GetEdge(rebuiltChord), tolerance))
            throw new InvalidOperationException("The drafted cylinder did not preserve the neutral hinge chord.");

        for (var i = 0; i < edgeSources.Length; i++)
            edgeSources[i] = [];
        edgeSources[rebuiltChord.Index] = [chord.Index];
        result._edges[rebuiltChord.Index] = result._edges[rebuiltChord.Index] with { MassAttribute = GetEdge(chord).MassAttribute };
        var oldRims = (firstNeutral ? firstCapEdges : secondCapEdges).Where(id => id != chord).ToArray();
        foreach (var rim in result.GetFaceEdgeIds(cap))
        {
            if (rim == rebuiltChord)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var edge = result.GetEdge(rim);
            var carriers = result.GetRadialEdgeUses(rim).ToArray().Where(use => use.Face != cap).ToArray();
            if (carriers is not [{ Face: var outputWall }] || result.GetFace(outputWall).SurfaceLabel is not CylinderFaceLabel)
                throw new InvalidOperationException("The neutral cap rim does not meet a cylindrical wall.");
            var originWall = faceSources[outputWall.Index][0];
            var sources = oldRims.Where(old => GetRadialEdgeUses(old).ToArray().Any(use => use.Face.Index == originWall))
                .ToArray();
            var ring = new Circle3d(frame.Translate(direction.Scale(height)), radius);
            if (sources is not [var source] || !DraftRimContainsArc(ring, GetEdge(source), edge, tolerance))
                throw new InvalidOperationException("The neutral cap rim does not follow its original circular edge.");
            edgeSources[rim.Index] = [source.Index];
            result._edges[rim.Index] = edge with { MassAttribute = GetEdge(source).MassAttribute };
        }

        var awayRims = firstNeutral ? secondCapEdges : firstCapEdges;
        var lowerRing = new Circle3d(frame, radius);
        foreach (var rim in result.GetFaceEdgeIds(otherCap))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var carriers = result.GetRadialEdgeUses(rim).ToArray().Where(use => use.Face != otherCap).ToArray();
            if (carriers is not [{ Face: var outputWall }] || result.GetFace(outputWall).SurfaceLabel is not CylinderFaceLabel)
                continue;
            var sourceWall = faceSources[outputWall.Index][0];
            var sources = awayRims.Where(id => GetRadialEdgeUses(id).ToArray().Any(use => use.Face.Index == sourceWall)).ToArray();
            var edge = result.GetEdge(rim);
            if (sources is not [var source] || !DraftRimContainsArc(lowerRing, edge, GetEdge(source), tolerance))
                continue;
            edgeSources[rim.Index] = [source.Index];
            result._edges[rim.Index] = edge with { MassAttribute = GetEdge(source).MassAttribute };
        }
        if (oldSeam is { } held)
        {
            var seams = Enumerable.Range(0, result._edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
                result.GetRadialEdgeUses(id).ToArray() is [{ Face: var firstWall }, { Face: var secondWall }] &&
                firstWall != secondWall && result.GetFace(firstWall).SurfaceLabel is CylinderFaceLabel &&
                result.GetFace(secondWall).SurfaceLabel is CylinderFaceLabel &&
                DraftRimSameLineEnds(GetEdge(held), result.GetEdge(id), tolerance)).ToArray();
            if (seams is not [var kept])
                throw new InvalidOperationException("The drafted cylinder did not retain its original longitudinal seam.");
            edgeSources[kept.Index] = [held.Index];
            result._edges[kept.Index] = result.GetEdge(kept) with { MassAttribute = GetEdge(held).MassAttribute };
        }
        var retainedEdges = edgeSources.SelectMany(ids => ids).ToHashSet();
        if (Enumerable.Range(0, _edges.Length).Any(i => _edges[i].MassAttribute is not null && !retainedEdges.Contains(i)))
            throw new InvalidOperationException("The drafted cylinder cannot carry an attribute on the removed boundary.");

        return (result, faceSources, edgeSources);
    }

    private bool DraftRimCapUsesCylinderWalls(BrepEdgeId[] edges, BrepFaceId cap, BrepEdgeId chord,
        List<(BrepFaceId Face, CylinderFaceLabel Wall)> walls)
    {
        var neighbors = new HashSet<BrepFaceId>();
        foreach (var edge in edges)
        {
            if (edge == chord)
                continue;
            var adjacent = GetRadialEdgeUses(edge).ToArray().Where(use => use.Face != cap).ToArray();
            if (adjacent is not [{ Face: var neighbor }] || !walls.Any(wall => wall.Face == neighbor) || !neighbors.Add(neighbor))
                return false;
        }
        return neighbors.Count == walls.Count;
    }

    private bool DraftRimChordOnPlane(BrepEdgeId chord, Plane3d plane, double tolerance)
    {
        var edge = GetEdge(chord);
        return BrepCurveGeometry.ToBoundedSpline(edge, 0).TryReadOffsetLine(tolerance, out _) &&
            edge.StartVertex is { } start && edge.EndVertex is { } end &&
            Math.Abs(GetVertex(start).Point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance &&
            Math.Abs(GetVertex(end).Point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance;
    }

    private static bool DraftRimSameLineEnds(BrepEdge source, BrepEdge result, double tolerance)
    {
        var a = source.Curve.Evaluate(source.Interval.Min);
        var b = source.Curve.Evaluate(source.Interval.Max, SplineKnotSide.Left);
        var c = result.Curve.Evaluate(result.Interval.Min);
        var d = result.Curve.Evaluate(result.Interval.Max, SplineKnotSide.Left);
        return BrepCurveGeometry.ToBoundedSpline(result, 0).TryReadOffsetLine(tolerance, out _) &&
            ((a.OffsetFrom(c).Length <= tolerance && b.OffsetFrom(d).Length <= tolerance) ||
             (a.OffsetFrom(d).Length <= tolerance && b.OffsetFrom(c).Length <= tolerance));
    }

    private static bool DraftRimContainsArc(Circle3d ring, BrepEdge container, BrepEdge contained, double tolerance)
    {
        if (ConicSectionForm.FromSpline(ring, BrepCurveGeometry.ToBoundedSpline(container, 0)) is not { } outer ||
            ConicSectionForm.FromSpline(ring, BrepCurveGeometry.ToBoundedSpline(contained, 0)) is not { } inner)
            return false;
        var angular = tolerance / ring.Radius;
        if (outer.Angles.Length >= Math.Tau - angular)
            return true;
        // Shift the bounded inner arc by complete turns in the common cylinder frame.
        var unwrap = Math.Round((outer.Angles.Midpoint - inner.Angles.Midpoint) / Math.Tau) * Math.Tau;
        return inner.Angles.Min + unwrap >= outer.Angles.Min - angular &&
            inner.Angles.Max + unwrap <= outer.Angles.Max + angular;
    }
}
