// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the two-sector, same-loop face split in topology/brep/p5.rs and p9.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal (Brep Body, BrepEdgeId Edge, BrepFaceId? NewFace) InsertFaceSection(BrepFaceId id, BrepEdge section,
        ICurve3d trim, double tolerance, CancellationToken cancellationToken, bool preserveOpenSelfCrossings = false,
        bool fitSectionEndpoints = false, bool mergeEndpointRoundoff = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = GetFace(id);
        if (face.Loops.IsEmpty || section.StartVertex is not { } start || section.EndVertex is not { } end)
            throw new NotSupportedException("This face edit needs incident endpoint vertices.");
        if (GetLoop(face.Loops[0]).TrimCount == 0)
            throw new NotSupportedException("Sections on a face with an implicit perimeter require a separate trim representation.");

        var interval = section.Interval;
        var uvCurve = BrepCurveGeometry.ToBoundedSpline(trim, interval, tolerance);
        var region = new FaceUvRegion(this, face);
        if (fitSectionEndpoints &&
            FitSectionEndpoints(face, section, start, end, uvCurve, region.Resolution, tolerance, cancellationToken) is { } fit)
        {
            (uvCurve, var edgeTolerance) = fit;
            trim = uvCurve;
            section = section with { Tolerance = edgeTolerance };
        }
        var trace = new CurveOnSurface(face.Surface, uvCurve);
        var firstUv = trace.EvaluateUv(interval.Min);
        var lastUv = trace.EvaluateUv(interval.Max, SplineKnotSide.Left);
        var firstSite = FindFaceSectionSector(face, start, firstUv, region.Resolution);
        var lastSite = FindFaceSectionSector(face, end, lastUv, region.Resolution);
        var closed = start == end && firstSite == lastSite;
        if (closed && (GetLoop(face.Loops[firstSite.Loop]).Vertex != start ||
                double.Hypot(firstUv.X - lastUv.X, firstUv.Y - lastUv.Y) > region.Resolution * 8))
            throw new NotSupportedException("A separating closed section needs one interior vertex loop and a closed UV trace.");
        if (start == end && !closed && (firstSite.Loop != lastSite.Loop || !AreOppositePeriodicTrimEnds(face.Surface, firstUv, lastUv)))
            throw new NotSupportedException("A closed spatial section with open UV ends needs two sectors at one periodic seam.");
        var partition = ClassifyFaceCurve(id, trace, tolerance, cancellationToken).Intervals;
        if (partition.IsEmpty || !MatchesEndpoint(partition[0].Start.Classification, start, firstSite) ||
            !MatchesEndpoint(partition[^1].End.Classification, end, lastSite))
            throw new InvalidOperationException("The UV section endpoints do not identify the requested face vertices.");
        var firstInterval = 0;
        var lastInterval = partition.Length - 1;
        if (mergeEndpointRoundoff && start != end)
        {
            // A shallow rim crossing can give both the authored endpoint and its solved contact
            // distinct floating-point parameters at the same vertex. Keep the trim and its bounds.
            while (firstInterval < lastInterval &&
                IsEndpointRoundoff(partition[firstInterval], partition[firstInterval + 1].Start, start, firstUv))
                firstInterval++;
            while (lastInterval > firstInterval &&
                IsEndpointRoundoff(partition[lastInterval], partition[lastInterval - 1].End, end, lastUv))
                lastInterval--;
        }
        for (var i = firstInterval; i <= lastInterval; i++)
        {
            if (partition[i].Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                (i != firstInterval && partition[i].Start.Classification.Location != BrepFacePointLocation.Interior) ||
                (i != lastInterval && partition[i].End.Classification.Location != BrepFacePointLocation.Interior))
                throw new InvalidOperationException("The section must lie in the open face between its endpoint vertices.");
        }
        ValidateEndpoint(start, interval.Min, SplineKnotSide.Right);
        ValidateEndpoint(end, interval.Max, SplineKnotSide.Left);
        var self = uvCurve.IntersectSelf(region.Resolution);
        var paramResolution = 64 * (double.BitIncrement(1d) - 1) * Math.Max(interval.Length, interval.MaximumMagnitude);
        if (self.Points.Any(point => !IsAllowedContact(point)) ||
            self.LinearOverlaps.Length != 0 || self.CurvedOverlaps.Length != 0)
            throw new InvalidOperationException("The UV section intersects itself.");

        var newEdge = new BrepEdgeId(_edges.Length);
        var authoredTrim = new BoundedUvCurve(trim, interval);
        if (closed)
            return SplitFaceAlongClosedSection(id, section, authoredTrim, uvCurve, firstSite.Loop, tolerance, cancellationToken);
        if (firstSite.Loop != lastSite.Loop)
            return BridgeFaceLoops(id, section, authoredTrim, firstSite, lastSite, cancellationToken);
        var splitIndex = firstSite.Loop;
        var splitId = face.Loops[splitIndex];
        var sourceLoop = GetLoop(splitId);
        var newFace = new BrepFaceId(_faces.Length);
        var newLoop = new BrepLoopId(_loops.Length);
        var retained = ReadPath(firstSite.Trim, lastSite.Trim, reversed: true);
        var added = ReadPath(lastSite.Trim, firstSite.Trim, reversed: false);
        var retainedStart = firstSite.Trim;
        var addedStart = lastSite.Trim;
        if (splitIndex != 0)
        {
            var firstWinding = ReadLoopOrientation(retained, region.Resolution, cancellationToken);
            var secondWinding = ReadLoopOrientation(added, region.Resolution, cancellationToken);
            if (firstWinding == BrepLoopOrientation.Undetermined || secondWinding == BrepLoopOrientation.Undetermined || firstWinding == secondWinding)
                throw new InvalidOperationException("An inner-loop split must form a clockwise hole and a counterclockwise outer boundary.");
            if (firstWinding == BrepLoopOrientation.Counterclockwise)
            {
                (retained, added) = (added, retained);
                (retainedStart, addedStart) = (addedStart, retainedStart);
            }
        }
        BrepLoop[] loops = [.. _loops, added];
        loops[splitId.Index] = retained;
        BrepEdge[] edges = [.. _edges, section];
        var retainedLoops = new List<BrepLoopId> { face.Loops[0] };
        var addedLoops = new List<BrepLoopId> { newLoop };
        var loopOwners = new (BrepFaceId Face, int LoopIndex)[face.Loops.Length];
        loopOwners[0] = (id, 0);
        if (face.Loops.Length > 1)
        {
            var draft = new Brep(_vertices, edges, loops, _faces, _shells, _regions, tolerance: Tolerance);
            var retainedRegion = splitIndex == 0 ? new FaceUvRegion(draft, face.WithLoops([splitId])) : null;
            var addedRegion = new FaceUvRegion(draft, face.WithLoops([newLoop]));
            for (var i = 1; i < face.Loops.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loopId = face.Loops[i];
                if (i == splitIndex)
                {
                    loopOwners[i] = (id, retainedLoops.Count);
                    retainedLoops.Add(loopId);
                    continue;
                }
                var uv = ReadLoopWitness(face, loopId, tolerance);
                var location = addedRegion.Classify(uv, out _);
                var inAdded = location == FaceUvRegion.UvLocation.Inside;
                if (location == FaceUvRegion.UvLocation.Boundary || retainedRegion is not null && retainedRegion.IsInterior(uv) == inAdded)
                    throw new InvalidOperationException("The existing hole could not be assigned to one side of the section.");
                var destination = inAdded ? addedLoops : retainedLoops;
                loopOwners[i] = (inAdded ? newFace : id, destination.Count);
                destination.Add(loopId);
            }
        }

        var retainedSection = retained.GetTrim(retained.TrimCount - 1);
        var addedSection = added.GetTrim(added.TrimCount - 1);
        return FinishFaceSectionSplit(id, edges, loops, retainedLoops, addedLoops, RemapUse,
            new(id, loopOwners[splitIndex].LoopIndex, retained.TrimCount - 1, retainedSection.IsReversed),
            new(newFace, 0, added.TrimCount - 1, addedSection.IsReversed), cancellationToken);

        bool IsAllowedContact(SplineCurveIntersection point) => closed
            ? Math.Abs(point.FirstParameter - interval.Min) <= paramResolution && Math.Abs(point.SecondParameter - interval.Max) <= paramResolution
            : preserveOpenSelfCrossings && point.Contact.Kind == CurveIntersectionContactKind.Crossing &&
              point.FirstParameter - interval.Min > paramResolution && interval.Max - point.SecondParameter > paramResolution;

        void ValidateEndpoint(BrepVertexId vertexId, double parameter, SplineKnotSide side)
        {
            var vertex = GetVertex(vertexId);
            var point = section.Curve.Evaluate(parameter, side);
            if (point.OffsetFrom(vertex.Point).Length > Math.Max(tolerance, vertex.Tolerance) ||
                point.OffsetFrom(trace.Evaluate(parameter, side)).Length > Math.Max(tolerance, section.Tolerance))
                throw new InvalidOperationException("The section, trim, and endpoint vertex do not meet within tolerance.");
        }

        bool MatchesEndpoint(BrepFaceUvClassification contact, BrepVertexId vertex, FaceSectionSector sector) =>
            contact.Vertex == vertex || GetLoop(face.Loops[sector.Loop]).Vertex == vertex &&
            contact.Location == BrepFacePointLocation.Interior;

        bool IsEndpointRoundoff(BrepFaceCurveInterval part, BrepFaceCurveStation retainedLimit, BrepVertexId vertex, Point2d endpoint)
        {
            if (part.Start.Classification.Vertex != vertex || part.End.Classification.Vertex != vertex ||
                retainedLimit.Classification.Vertex != vertex ||
                part.Midpoint.Classification.Location is not (BrepFacePointLocation.Edge or BrepFacePointLocation.Vertex) ||
                uvCurve.HasPointQueryBreak(part.Start.Parameter) || uvCurve.HasPointQueryBreak(part.End.Parameter) ||
                !CertifiedCurveSegments.TryReadProfile(uvCurve, new(part.Start.Parameter, part.End.Parameter), out var hulls) ||
                !CertifiedCurveSegments.TryGetPoint(uvCurve, retainedLimit.Parameter, retainedLimit.Side, out var retainedPoint) ||
                hulls.Count == 0)
                return false;
            var anchor = new RoundedVector3d(new Point3d(endpoint.X, endpoint.Y, 0));
            if (!((retainedPoint - anchor).ScaledLength().High <= region.Resolution))
                return false;
            foreach (var hull in hulls)
            foreach (var control in hull)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!(control.Weight.Low > 0 && (control.Project() - anchor).ScaledLength().High <= region.Resolution))
                    return false;
            }
            return true;
        }

        BrepLoop ReadPath(int from, int to, bool reversed)
        {
            var path = new List<BrepTrim>();
            for (var i = from; i != to; i = (i + 1) % sourceLoop.TrimCount)
                path.Add(sourceLoop.GetTrim(i));
            path.Add(new(newEdge, null, reversed, authoredTrim));
            return new(path.ToArray());
        }

        BrepEdgeUseReference RemapUse(BrepEdgeUseReference use)
        {
            if (use.Face != id)
                return use;
            var owner = loopOwners[use.LoopIndex];
            if (use.LoopIndex != splitIndex)
                return use with { Face = owner.Face, LoopIndex = owner.LoopIndex };
            var retainedIndex = (use.TrimIndex + sourceLoop.TrimCount - retainedStart) % sourceLoop.TrimCount;
            if (retainedIndex < retained.TrimCount - 1)
                return use with { LoopIndex = owner.LoopIndex, TrimIndex = retainedIndex };
            var addedIndex = (use.TrimIndex + sourceLoop.TrimCount - addedStart) % sourceLoop.TrimCount;
            return use with { Face = newFace, LoopIndex = 0, TrimIndex = addedIndex };
        }
    }

    private Point2d ReadLoopWitness(BrepFace face, BrepLoopId id, double tolerance)
    {
        var loop = GetLoop(id);
        if (loop.Vertex is { } vertex)
        {
            if (!face.Surface.TryDropPoint(GetVertex(vertex).Point, out var drop, mode: SurfacePointDropMode.OnSurface,
                    distanceTolerance: tolerance) || drop.HasMultipleSolutions)
                throw new InvalidOperationException("The vertex loop has no unique UV witness for the face split.");
            return drop.Parameters;
        }
        var boundary = loop.GetTrim(0).ParameterCurve;
        var point = boundary.Evaluate(double.Lerp(boundary.DomainStart, boundary.DomainEnd, .5));
        return new(point.X, point.Y);
    }

    private (Brep Body, BrepEdgeId Edge, BrepFaceId NewFace) FinishFaceSectionSplit(BrepFaceId id, BrepEdge[] edges,
        BrepLoop[] loops, List<BrepLoopId> retained, List<BrepLoopId> added, Converter<BrepEdgeUseReference, BrepEdgeUseReference> remap,
        BrepEdgeUseReference firstUse, BrepEdgeUseReference secondUse, CancellationToken cancellationToken) =>
        FinishFaceSplitWithRadialCycles(id, edges, loops, [retained, added], remap, [[firstUse, secondUse]], null, cancellationToken);

    private (Brep Body, BrepEdgeId Edge, BrepFaceId NewFace) FinishFaceSplitWithRadialCycles(BrepFaceId id, BrepEdge[] edges,
        BrepLoop[] loops, List<BrepLoopId>[] patches, Converter<BrepEdgeUseReference, BrepEdgeUseReference> remap,
        BrepEdgeUseReference[][] newCycles, BrepFace[]? mappedFaces, CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var newFace = new BrepFaceId(_faces.Length);
        var newEdge = new BrepEdgeId(_edges.Length);
        var faces = new BrepFace[_faces.Length + patches.Length - 1];
        (mappedFaces ?? _faces).CopyTo(faces, 0);
        for (var patch = 0; patch < patches.Length; patch++)
            faces[GetSplitFaceId(id, patch).Index] = face.WithLoops(patches[patch].ToArray());
        var shells = (BrepShell[])_shells.Clone();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (!shell.Faces.Contains(new(id, false)) && !shell.Faces.Contains(new(id, true)))
                continue;
            var faceUses = new List<BrepFaceUse>();
            foreach (var use in shell.Faces)
            {
                faceUses.Add(use);
                if (use.Face == id)
                    for (var patch = 1; patch < patches.Length; patch++)
                        faceUses.Add(use with { Face = GetSplitFaceId(id, patch) });
            }
            shells[i] = new(shell.Region, faceUses.ToArray(), shell.WireEdges.ToArray(), shell.Vertex);
        }

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < _authoredRadialUses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_authoredRadialUses[i] is { } cycle)
                    radial[i] = Array.ConvertAll(cycle, remap);
            }
            newCycles.CopyTo(radial, edges.Length - newCycles.Length);
        }
        cancellationToken.ThrowIfCancellationRequested();
        var result = new Brep(_vertices, edges, loops, faces, shells, _regions, radial, tolerance: Tolerance);
        return (result.ReanchorAuthoredRadialUses(cancellationToken), newEdge, newFace);
    }

    private BrepFaceId GetSplitFaceId(BrepFaceId source, int patch) =>
        patch == 0 ? source : new(_faces.Length + patch - 1);

    private static bool AreOppositePeriodicTrimEnds(BSplineSurface surface, Point2d first, Point2d last)
    {
        var domain = surface.ActiveSurfaceBounds;
        var resolution = 8 * FaceUvRegion.ReadResolution(domain);
        return Math.Abs(first.Y - last.Y) <= resolution && Opposite(first.X, last.X, domain.U) && surface.IsPeriodic(SurfaceParameterAxis.U) ||
            Math.Abs(first.X - last.X) <= resolution && Opposite(first.Y, last.Y, domain.V) && surface.IsPeriodic(SurfaceParameterAxis.V);

        bool Opposite(double a, double b, ParameterInterval interval) =>
            Math.Abs(Math.Min(a, b) - interval.Min) <= resolution && Math.Abs(Math.Max(a, b) - interval.Max) <= resolution;
    }

    private FaceSectionSector FindFaceSectionSector(BrepFace face, BrepVertexId vertex, Point2d uv, double resolution)
    {
        FaceSectionSector? sector = null;
        for (var index = 0; index < face.Loops.Length; index++)
        {
            var loop = GetLoop(face.Loops[index]);
            if (loop.Vertex == vertex)
                Remember(new(index, 0));
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var boundary = loop.GetTrim(i);
                var atStart = boundary.SingularVertex;
                if (boundary.Edge is { } edgeId)
                {
                    var edge = GetEdge(edgeId);
                    atStart = boundary.IsReversed ? edge.EndVertex : edge.StartVertex;
                }
                if (atStart != vertex)
                    continue;
                var curve = boundary.ParameterCurve;
                var point = boundary.IsReversed ? curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left) : curve.Evaluate(curve.DomainStart);
                if (double.Hypot(point.X - uv.X, point.Y - uv.Y) <= resolution * 8)
                    Remember(new(index, i));
            }
        }
        return sector ?? throw new NotSupportedException("The section endpoint has no matching boundary sector.");

        void Remember(FaceSectionSector match)
        {
            if (sector.HasValue)
                throw new NotSupportedException("More than one boundary sector matches the section endpoint.");
            sector = match;
        }
    }

    private readonly record struct FaceSectionSector(int Loop, int Trim);
}
