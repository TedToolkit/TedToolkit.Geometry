// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the two-sector, same-loop face split in topology/brep/p5.rs and p9.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal (Brep Body, BrepEdgeId Edge, BrepFaceId? NewFace) InsertFaceSection(BrepFaceId id, BrepEdge section,
        ICurve3d trim, double tolerance, CancellationToken cancellationToken, bool preserveOpenSelfCrossings = false,
        bool fitSectionEndpoints = false, bool mergeEndpointRoundoff = false,
        TangentBoxEndpointAuthority? tangentEndpointAuthority = null, HeldTangentBaseRimEndpoint? heldTangentBaseRim = null,
        bool nativeSweepGuideOrder = false, NativeSweepSectionAuthority? nativeSweepSection = null)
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
        var firstAxial = fitSectionEndpoints ? TryFitAxialSlitSector(id, face, section, start, uvCurve, atEnd: false, tolerance, cancellationToken) : null;
        if (firstAxial is { } firstFit)
            trim = uvCurve = firstFit.Trim;
        var lastAxial = fitSectionEndpoints ? TryFitAxialSlitSector(id, face, section, end, uvCurve, atEnd: true, tolerance, cancellationToken) : null;
        if (lastAxial is { } lastFit)
            trim = uvCurve = lastFit.Trim;
        var trace = new CurveOnSurface(face.Surface, uvCurve);
        var firstUv = trace.EvaluateUv(interval.Min);
        var lastUv = trace.EvaluateUv(interval.Max, SplineKnotSide.Left);
        var firstSite = nativeSweepSection is { } authority
            ? ReadNativeSweepBoundarySector(face, start, authority.Start)
            : firstAxial?.Site ?? FindFaceSectionSector(face, start, firstUv, region.Resolution, uvCurve,
                atEnd: false, cancellationToken, section);
        var lastSite = nativeSweepSection is { } native
            ? ReadNativeSweepBoundarySector(face, end, native.End)
            : lastAxial?.Site ?? FindFaceSectionSector(face, end, lastUv, region.Resolution, uvCurve,
                atEnd: true, cancellationToken, section);
        var closed = start == end && firstSite == lastSite;
        if (closed && (GetLoop(face.Loops[firstSite.Loop]).Vertex != start ||
                double.Hypot(firstUv.X - lastUv.X, firstUv.Y - lastUv.Y) > region.Resolution * 8))
            throw new NotSupportedException("A separating closed section needs one interior vertex loop and a closed UV trace.");
        if (start == end && !closed && (firstSite.Loop != lastSite.Loop || !AreOppositePeriodicTrimEnds(face.Surface, firstUv, lastUv)))
            throw new NotSupportedException("A closed spatial section with open UV ends needs two sectors at one periodic seam.");
        // A native sweep imprint has already classified both 3D boundary crossings.
        // The raw UV guide and the boundary pcurve retain their own tolerated lifts.
        if (nativeSweepSection is null)
        {
            var partition = ClassifyFaceCurve(id, trace, tolerance, cancellationToken).Intervals;
            if (partition.IsEmpty || !MatchesEndpoint(partition[0].Start.Classification, start, firstSite) ||
                !MatchesEndpoint(partition[^1].End.Classification, end, lastSite))
                throw new InvalidOperationException("The UV section endpoints do not identify the requested face vertices.");
            var firstInterval = 0;
            var lastInterval = partition.Length - 1;
            var allowsConicalEndpointRoundoff = fitSectionEndpoints && face.SurfaceLabel is ConeFaceLabel;
            if ((mergeEndpointRoundoff || allowsConicalEndpointRoundoff) && start != end)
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
        }
        ValidateEndpoint(start, interval.Min, SplineKnotSide.Right, firstSite);
        ValidateEndpoint(end, interval.Max, SplineKnotSide.Left, lastSite);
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
        var guideStartsOuterCycles = nativeSweepGuideOrder && splitIndex == 0;
        var newFace = new BrepFaceId(_faces.Length);
        var newLoop = new BrepLoopId(_loops.Length);
        var retained = ReadPath(firstSite.Trim, lastSite.Trim, reversed: true);
        var added = ReadPath(lastSite.Trim, firstSite.Trim, reversed: false);
        var retainedStart = firstSite.Trim;
        var addedStart = lastSite.Trim;
        if (guideStartsOuterCycles)
        {
            // make_edge_in_face_with_vu_with_curve_identity retains the increasing use
            // on the old authored loop, and collects each loop from its new guide use.
            (retained, added) = (added, retained);
            (retainedStart, addedStart) = (addedStart, retainedStart);
        }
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

        var retainedSectionIndex = guideStartsOuterCycles ? 0 : retained.TrimCount - 1;
        var addedSectionIndex = guideStartsOuterCycles ? 0 : added.TrimCount - 1;
        var retainedSection = retained.GetTrim(retainedSectionIndex);
        var addedSection = added.GetTrim(addedSectionIndex);
        var split = FinishFaceSectionSplit(id, edges, loops, retainedLoops, addedLoops, RemapUse,
            new(id, loopOwners[splitIndex].LoopIndex, retainedSectionIndex, retainedSection.IsReversed),
            new(newFace, 0, addedSectionIndex, addedSection.IsReversed), cancellationToken);
        if (fitSectionEndpoints && start != end)
            split.Body = split.Body.CoverImprintedSectionEndpointRoundoff(split.Edge, start, end, tolerance, cancellationToken);
        return split;

        bool IsAllowedContact(SplineCurveIntersection point) => closed
            ? Math.Abs(point.FirstParameter - interval.Min) <= paramResolution && Math.Abs(point.SecondParameter - interval.Max) <= paramResolution
            : preserveOpenSelfCrossings && point.Contact.Kind == CurveIntersectionContactKind.Crossing &&
              point.FirstParameter - interval.Min > paramResolution && interval.Max - point.SecondParameter > paramResolution;

        void ValidateEndpoint(BrepVertexId vertexId, double parameter, SplineKnotSide side, FaceSectionSector sector)
        {
            var vertex = GetVertex(vertexId);
            var point = section.Curve.Evaluate(parameter, side);
            if ((point.OffsetFrom(vertex.Point).Length > Math.Max(tolerance, vertex.Tolerance) ||
                point.OffsetFrom(trace.Evaluate(parameter, side)).Length > Math.Max(tolerance, section.Tolerance)) &&
                !FitsTangentBoxEndpoint(vertexId, vertex.Point, point, parameter, side, sector) &&
                !FitsHeldTangentBaseRim(parameter, side, vertex.Point, point))
                throw new InvalidOperationException("The section, trim, and endpoint vertex do not meet within tolerance.");
        }

        bool FitsHeldTangentBaseRim(double parameter, SplineKnotSide side, Point3d vertex, Point3d guide)
        {
            if (heldTangentBaseRim is not { } held || parameter != held.SectionParameter ||
                !ReferenceEquals(face.Surface, held.CapForm) || held.RimContact.Witness.SurfaceParameters is not { } heldUv ||
                trace.EvaluateUv(parameter, side) != heldUv)
                return false;

            // Imprint already resolved the actual rim vertex and its sector in this cap. Only
            // this end of the unchanged box-space diameter can spend the proved cap lift reach.
            var lift = trace.Evaluate(parameter, side);
            return CurveGapQueries.TryBoundPointDistance(guide, held.BoxPoint, out var guideError) && guideError <= held.Roundoff &&
                CurveGapQueries.TryBoundPointDistance(vertex, held.RimContact.Witness.Point, out var vertexError) &&
                vertexError <= held.Roundoff &&
                CurveGapQueries.TryBoundPointDistance(guide, vertex, out var vertexGap) && vertexGap <= held.LiftReach &&
                CurveGapQueries.TryBoundPointDistance(guide, lift, out var trimGap) && trimGap <= held.LiftReach;
        }

        bool FitsTangentBoxEndpoint(BrepVertexId vertex, Point3d held, Point3d guide, double parameter, SplineKnotSide side,
            FaceSectionSector sector)
        {
            if (tangentEndpointAuthority is not { } authority || face.Plane is null)
                return false;
            var station = vertex == authority.Bottom.BoxCorner ? authority.Bottom : authority.Top;
            if (vertex != station.BoxCorner || held != station.BoxPoint ||
                !CurveGapQueries.TryBoundPointDistance(guide, station.CylinderPoint, out var guideError) ||
                guideError > authority.Roundoff)
                return false;

            // The ordinary sector and partition already resolved the original box vertex.
            // Its authored chart endpoint must agree exactly before spending the contact band.
            var loop = GetLoop(face.Loops[sector.Loop]);
            if (loop.Vertex.HasValue || loop.TrimCount == 0)
                return false;
            var boundary = loop.GetTrim(sector.Trim);
            if (boundary.Edge is not { } edgeId)
                return false;
            var edge = GetEdge(edgeId);
            if ((boundary.IsReversed ? edge.EndVertex : edge.StartVertex) != vertex ||
                EvaluateParameterTrim(boundary, 0) != trace.EvaluateUv(parameter, side))
                return false;

            var lift = trace.Evaluate(parameter, side);
            return CurveGapQueries.TryBoundPointDistance(lift, station.BoxPoint, out var liftError) &&
                liftError <= authority.Roundoff &&
                CurveGapQueries.TryBoundPointDistance(guide, held, out var vertexGap) && vertexGap <= authority.ContactReach &&
                CurveGapQueries.TryBoundPointDistance(guide, lift, out var trimGap) && trimGap <= authority.ContactReach;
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
            if (mergeEndpointRoundoff)
                return true;

            // A conical chart can repeat the cap station where the fitted section starts with a tangential component.
            var endpointVertex = GetVertex(vertex);
            var limit = Math.Min(tolerance, Math.Max(Tolerance, endpointVertex.Tolerance));
            return section.Curve.TryBoundDistanceToPoint(part.Parameters, endpointVertex.Point, out var gap) && gap <= limit;
        }

        BrepLoop ReadPath(int from, int to, bool reversed)
        {
            var path = new List<BrepTrim>();
            var guide = new BrepTrim(newEdge, null, reversed, authoredTrim);
            if (guideStartsOuterCycles)
                path.Add(guide);
            for (var i = from; i != to; i = (i + 1) % sourceLoop.TrimCount)
                path.Add(sourceLoop.GetTrim(i));
            if (!guideStartsOuterCycles)
                path.Add(guide);
            return new(path.ToArray());
        }

        BrepEdgeUseReference RemapUse(BrepEdgeUseReference use)
        {
            if (use.Face != id)
                return use;
            var owner = loopOwners[use.LoopIndex];
            if (use.LoopIndex != splitIndex)
                return use with { Face = owner.Face, LoopIndex = owner.LoopIndex };
            var guideOffset = guideStartsOuterCycles ? 1 : 0;
            var retainedIndex = (use.TrimIndex + sourceLoop.TrimCount - retainedStart) % sourceLoop.TrimCount;
            if (retainedIndex < retained.TrimCount - 1)
                return use with { LoopIndex = owner.LoopIndex, TrimIndex = retainedIndex + guideOffset };
            var addedIndex = (use.TrimIndex + sourceLoop.TrimCount - addedStart) % sourceLoop.TrimCount;
            return use with { Face = newFace, LoopIndex = 0, TrimIndex = addedIndex + guideOffset };
        }
    }

    // A transverse circular section can meet both axial parts of a two-sided cylindrical slit.
    // Their physical carriers agree while their directed occurrences leave into different sectors.
    private (BSplineCurve Trim, FaceSectionSector Site)? TryFitAxialSlitSector(BrepFaceId owner, BrepFace face, BrepEdge section,
        BrepVertexId vertex, BSplineCurve trim, bool atEnd, double tolerance, CancellationToken token)
    {
        if (face is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralSweep: null, ProceduralBlend: null } ||
            section.CurveLabel is not Circle3d circle || section.Curve is not BSplineCurve guide ||
            !trim.IsClamped || trim.Degree < 2 || trim.DomainStart != section.Interval.Min || trim.DomainEnd != section.Interval.Max)
            return null;
        var point = GetVertex(vertex).Point;
        var domain = face.Surface.ActiveSurfaceBounds;
        var uvRoundoff = CertifiedGeometry.Gamma(32) * (1 + domain.MaximumMagnitude);
        var modelRoundoff = CertifiedGeometry.Gamma(256) * (1 + point.MaximumMagnitude + cylinder.Frame.Origin.MaximumMagnitude);
        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        if (!(modelRoundoff < tolerance / 32 &&
              ((Interval)circle.Radius).TightSubtract(cylinder.Radius).Magnitude <= modelRoundoff &&
              new RoundedVector3d(circle.Frame.ZAxis).Cross(axis).ScaledLength().High <= CertifiedGeometry.Gamma(64) &&
              (new RoundedVector3d(circle.Center) - new RoundedVector3d(cylinder.Frame.Origin)).Cross(axis).ScaledLength().High <= modelRoundoff))
            return null;

        try
        {
            var controlIndex = atEnd ? trim.ControlPoints.Length - 1 : 0;
            var proposed = trim.ControlPoints[controlIndex];
            if (!domain.Contains(new(proposed.X, proposed.Y)))
                return null;
            var candidates = new List<(FaceSectionSector Site, int BackSlot, BrepTrim Out, BrepTrim Back)>(2);
            for (var i = 0; i < face.Loops.Length; i++)
            {
                var loop = GetLoop(face.Loops[i]);
                if (loop.Vertex == vertex)
                    return null;
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    token.ThrowIfCancellationRequested();
                    var outgoing = loop.GetTrim(j);
                    if (outgoing.Edge is not { } id || !StartsAt(GetEdge(id), outgoing.IsReversed))
                        continue;
                    var uv = EvaluateParameterTrim(outgoing, 0);
                    if (uv.DistanceTo(new(proposed.X, proposed.Y)) > uvRoundoff)
                        continue;
                    var previous = (j + loop.TrimCount - 1) % loop.TrimCount;
                    candidates.Add((new(i, j), previous, outgoing, loop.GetTrim(previous)));
                }
            }
            if (candidates is not [var a, var b] || a.Site.Loop != b.Site.Loop ||
                a.Out.Edge is not { } left || a.Back.Edge is not { } right || left == right ||
                a.Out.Edge != b.Back.Edge || a.Back.Edge != b.Out.Edge ||
                a.Out.IsReversed == b.Back.IsReversed || a.Back.IsReversed == b.Out.IsReversed ||
                !HasPairedOccurrences(left, new(owner, a.Site.Loop, a.Site.Trim, a.Out.IsReversed),
                    new(owner, b.Site.Loop, b.BackSlot, b.Back.IsReversed)) ||
                !HasPairedOccurrences(right, new(owner, b.Site.Loop, b.Site.Trim, b.Out.IsReversed),
                    new(owner, a.Site.Loop, a.BackSlot, a.Back.IsReversed)) ||
                !ReadAxialArm(a.Out, a.Out.IsReversed, out var first) || !ReadAxialArm(a.Back, !a.Back.IsReversed, out var second) ||
                !ReadAxialArm(b.Out, b.Out.IsReversed, out var third) || !ReadAxialArm(b.Back, !b.Back.IsReversed, out var fourth))
                return null;

            var tip = End(first, a.Out.IsReversed);
            if (tip != End(second, !a.Back.IsReversed) || tip != End(third, b.Out.IsReversed) || tip != End(fourth, !b.Back.IsReversed) ||
                new Point2d(tip.X, tip.Y).DistanceTo(new(proposed.X, proposed.Y)) > uvRoundoff ||
                !(domain.U.Min < tip.X && tip.X < domain.U.Max && domain.V.Min < tip.Y && tip.Y < domain.V.Max) ||
                (!AllFixed(first, second, third, fourth, axisU: true, tip.X) && !AllFixed(first, second, third, fourth, axisU: false, tip.Y)) ||
                !TryBoundEdgeTrimGap(left, tolerance, out _, token) || !TryBoundEdgeTrimGap(right, tolerance, out _, token))
                return null;
            var parameter = atEnd ? section.Interval.Max : section.Interval.Min;
            var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (!CurveGapQueries.TryBoundPointDistance(guide.Evaluate(parameter, side), point, out var spatialGap) || spatialGap > modelRoundoff ||
                !CurveGapQueries.TryBoundPointDistance(face.Surface.Evaluate(tip.X, tip.Y), point, out var tipGap) || tipGap > modelRoundoff)
                return null;

            var adjusted = trim.WithControlPoint(controlIndex, tip);
            if (FindDirectedFaceSectionSector(face, vertex, adjusted, atEnd, new(tip.X, tip.Y), [a.Site, b.Site], token,
                    readActiveBoundary: true) is not { } site ||
                !guide.TryBoundLiftGap(adjusted, face.Surface, out var gap, section.Interval, sufficientBound: tolerance,
                    cancellationToken: token) || gap > tolerance)
                return null;
            return (adjusted, site);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        bool StartsAt(BrepEdge edge, bool decreasing) => (decreasing ? edge.EndVertex : edge.StartVertex) == vertex;

        bool HasPairedOccurrences(BrepEdgeId id, BrepEdgeUseReference first, BrepEdgeUseReference second) =>
            GetRadialEdgeUses(id) is [var a, var b] && (a == first && b == second || a == second && b == first);

        bool ReadAxialArm(BrepTrim use, bool decreasing, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out BSplineCurve? parameters)
        {
            parameters = null;
            if (use.Edge is not { } id || use.ParameterCurve is not { } source || !StartsAt(GetEdge(id), decreasing))
                return false;
            var carrier = GetEdge(id);
            if (source.DomainStart != carrier.Interval.Min || source.DomainEnd != carrier.Interval.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(carrier.Curve, carrier.Interval) is not { } spatial ||
                BrepCurveGeometry.ReadExactAffineSpline(source, carrier.Interval) is not { IsClamped: true } active)
                return false;
            var authoredTip = decreasing ? source.Evaluate(carrier.Interval.Max, SplineKnotSide.Left) :
                source.Evaluate(carrier.Interval.Min, SplineKnotSide.Right);
            if (authoredTip != End(active, decreasing))
                return false;
            var anchor = new RoundedVector3d(point);
            foreach (var control in spatial.ControlPoints)
                if ((new RoundedVector3d(control) - anchor).Cross(axis).ScaledLength().High > modelRoundoff)
                    return false;
            parameters = active;
            return true;
        }

        static Point3d End(BSplineCurve arm, bool decreasing) => decreasing ? arm.ControlPoints[^1] : arm.ControlPoints[0];

        static bool AllFixed(BSplineCurve first, BSplineCurve second, BSplineCurve third, BSplineCurve fourth, bool axisU, double value) =>
            IsFixed(first, axisU, value) && IsFixed(second, axisU, value) && IsFixed(third, axisU, value) && IsFixed(fourth, axisU, value);

        // An exact axial trim carries the same angular parameter over its entire retained window.
        static bool IsFixed(BSplineCurve arm, bool axisU, double value)
        {
            foreach (var control in arm.ControlPoints)
                if ((axisU ? control.X : control.Y) != value)
                    return false;
            return true;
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

    private Brep CoverImprintedSectionEndpointRoundoff(BrepEdgeId inserted, BrepVertexId start, BrepVertexId end,
        double tolerance, CancellationToken cancellationToken)
    {
        BrepVertex[]? vertices = null;
        Cover(start, atEnd: false);
        Cover(end, atEnd: true);
        return vertices is null ? this : new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        void Cover(BrepVertexId id, bool atEnd)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = GetVertex(id);
            var roundoff = Math.Min(tolerance / 2, CertifiedGeometry.Gamma(64) * vertex.Point.MaximumMagnitude);
            if (!(vertex.Tolerance > 0 && vertex.Tolerance / 2 < roundoff))
                return;
            var center = new RoundedVector3d(vertex.Point);
            if (!TryReadEndGap(GetEdge(inserted), atEnd, center, out var maximum) ||
                !(vertex.Tolerance / 2 < maximum && maximum <= roundoff))
                return;

            // WR-469: the vertex zone is a diameter and must cover every incident spatial endpoint.
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == inserted.Index)
                    continue;
                var edge = _edges[i];
                if (!Include(edge, atEnd: false) || !Include(edge, atEnd: true))
                    return;
            }

            var needed = Math.BitIncrement(2 * maximum);
            if (!(needed <= tolerance))
                return;
            vertices ??= (BrepVertex[])_vertices.Clone();
            vertices[id.Index] = vertex with { Tolerance = needed };

            bool Include(BrepEdge edge, bool atEnd)
            {
                if ((atEnd ? edge.EndVertex : edge.StartVertex) != id)
                    return true;
                if (!TryReadEndGap(edge, atEnd, center, out var gap) || !(gap <= roundoff))
                    return false;
                maximum = Math.Max(maximum, gap);
                return true;
            }
        }

        static bool TryReadEndGap(BrepEdge edge, bool atEnd, RoundedVector3d center, out double gap)
        {
            gap = default;
            if (edge.Curve is not { } curve)
                return false;
            try
            {
                var point = curve.Evaluate(atEnd ? edge.Interval.Max : edge.Interval.Min,
                    atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
                gap = (new RoundedVector3d(point) - center).ScaledLength().High;
                return double.IsFinite(gap);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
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

    private FaceSectionSector FindFaceSectionSector(BrepFace face, BrepVertexId vertex, Point2d uv, double resolution,
        BSplineCurve? section = null, bool atEnd = false, CancellationToken cancellationToken = default, BrepEdge? spatial = null)
    {
        FaceSectionSector? sector = null;
        List<FaceSectionSector>? matching = null;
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
        if (matching is null)
            return sector ?? throw new NotSupportedException("The section endpoint has no matching boundary sector.");
        return FindDirectedFaceSectionSector(face, vertex, section!, atEnd, uv, matching, cancellationToken) ??
            TryModelSector(matching) ??
            throw new NotSupportedException("More than one boundary sector matches the section endpoint.");

        FaceSectionSector? TryModelSector(List<FaceSectionSector> candidates)
        {
            if (spatial is not { } edge || section is null)
                return null;
            try
            {
                return FindCylindricalSlitSector(face, vertex, uv, resolution, edge, section, atEnd, candidates, cancellationToken);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        void Remember(FaceSectionSector match)
        {
            if (sector is not { } first)
            {
                sector = match;
                return;
            }
            if (section is null)
                throw new NotSupportedException("More than one boundary sector matches the section endpoint.");
            (matching ??= [first]).Add(match);
        }
    }

    private FaceSectionSector? FindDirectedFaceSectionSector(BrepFace face, BrepVertexId vertex, BSplineCurve section,
        bool atEnd, Point2d uv, List<FaceSectionSector> candidates, CancellationToken cancellationToken, bool readActiveBoundary = false)
    {
        if (face.ProceduralSweep is not null || face.ProceduralBlend is not null)
            return null;
        if (face.Plane is null)
        {
            var support = face.NurbsForm;
            var at = support.ActiveSurfaceBounds.Clamp(uv);
            if (support.ClassifySingularity(at.X, at.Y, FaceQueryTolerance / 2) != SurfaceSingularDirections.None)
                return null;
        }
        if (!ReadArm(section, atEnd, out var commonTip, out var into))
            return null;

        FaceSectionSector? inside = null;
        foreach (var candidate in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetLoop(face.Loops[candidate.Loop]);
            if (loop.TrimCount == 0)
                return null;
            var begin = loop.GetTrim(candidate.Trim);
            var previous = loop.GetTrim((candidate.Trim + loop.TrimCount - 1) % loop.TrimCount);
            if (begin.Edge is not { } beginEdge || previous.Edge is not { } previousEdge || beginEdge == previousEdge)
                return null;
            var previousBoundary = GetEdge(previousEdge);
            if ((previous.IsReversed ? previousBoundary.StartVertex : previousBoundary.EndVertex) != vertex ||
                !ReadArm(ReadBoundary(begin), begin.IsReversed, out var firstTip, out var outgoing) || firstTip != commonTip ||
                !ReadArm(ReadBoundary(previous), !previous.IsReversed, out var lastTip, out var incoming) || lastTip != commonTip)
                return null;

            // Directions classify a local wedge only at a proved common tip. The material sector
            // runs counterclockwise from the outgoing arm to the reversed incoming arm.
            var afterOutgoing = ReadSectorSide(outgoing, into);
            var beforeIncoming = ReadSectorSide(into, incoming);
            if (afterOutgoing == 0 || beforeIncoming == 0)
                return null;
            var armOrder = ReadSectorSide(outgoing, incoming);
            if (afterOutgoing != beforeIncoming && armOrder == 0)
                return null;
            var enters = afterOutgoing == beforeIncoming ? afterOutgoing > 0 : armOrder < 0;
            if (enters)
            {
                if (inside.HasValue)
                    return null;
                inside = candidate;
            }
        }
        return inside;

        ICurve3d? ReadBoundary(BrepTrim use) => readActiveBoundary && use.ParameterCurve is { } curve
            ? BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd))
            : use.ParameterCurve;

        static bool ReadArm(ICurve3d? curve, bool decreasing, out Point2d tip, out RoundedVector3d direction)
        {
            tip = default;
            direction = default;
            if (curve is null || !CertifiedCurveSegments.TryRead(curve, new(curve.DomainStart, curve.DomainEnd),
                    decreasing, subdivisionDepth: 0, out var pieces) || pieces[0].Length < 2)
                return false;
            var controls = pieces[0];
            var enclosed = controls[0].Project();
            if (enclosed.IsFinite && enclosed.X.Low == enclosed.X.High && enclosed.Y.Low == enclosed.Y.High)
                tip = new(enclosed.X.Low, enclosed.Y.Low);
            else
            {
                // At a clamped Cartesian spline end, the endpoint is its authored control even
                // when rounding the homogeneous net makes its coordinate enclosure non-singleton.
                var parameter = decreasing ? curve.DomainEnd : curve.DomainStart;
                while (curve is BoundedUvCurve bounded)
                    curve = bounded.Source;
                if (curve is LineSegment3d line && parameter is >= 0 and <= 1)
                {
                    // Cutting an affine seam leaves its original clock. An exact
                    // affine evaluation can prove its exact tip even if the clipped net cannot.
                    if (!TryReadLineCoordinate(line.Start.X, line.End.X, parameter, out var x) ||
                        !TryReadLineCoordinate(line.Start.Y, line.End.Y, parameter, out var y))
                        return false;
                    tip = new(x, y);
                }
                else
                {
                    if (curve is not BSplineCurve { IsClamped: true } spline ||
                        parameter != (decreasing ? spline.DomainEnd : spline.DomainStart))
                        return false;
                    var end = decreasing ? spline.ControlPoints[^1] : spline.ControlPoints[0];
                    tip = new(end.X, end.Y);
                }
            }
            var delta = controls[1].Project() - new RoundedVector3d(new Point3d(tip.X, tip.Y, 0));
            direction = new(delta.X, delta.Y, default);
            return direction.IsFinite && direction.ScaledLength().Low > 0;

            static bool TryReadLineCoordinate(double start, double end, double t, out double point)
            {
                var (difference, residual) = FloatingPointExpansion.AddWithResidual(end, -start);
                point = Math.FusedMultiplyAdd(t, difference, start);
                if (!double.IsFinite(point) || !FloatingPointExpansion.TryScale([residual, difference], t, out var move))
                    return false;
                var exact = FloatingPointExpansion.Add(move, [start]);
                return FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(exact, [point]));
            }
        }

        static int ReadSectorSide(RoundedVector3d first, RoundedVector3d second)
        {
            var cross = first.X.TightMultiply(second.Y).TightSubtract(first.Y.TightMultiply(second.X));
            var margin = first.ScaledLength().TightMultiply(second.ScaledLength()).TightMultiply(.001).High;
            return cross.Low > margin ? 1 : cross.High < -margin ? -1 : 0;
        }
    }

    private FaceSectionSector? FindCylindricalSlitSector(BrepFace face, BrepVertexId vertex, Point2d uv, double resolution,
        BrepEdge section, BSplineCurve sectionTrim, bool atEnd, List<FaceSectionSector> candidates, CancellationToken cancellationToken)
    {
        if (face.SurfaceLabel is not CylinderFaceLabel cylinder || face.ProceduralSweep is not null ||
            face.ProceduralBlend is not null || section.CurveLabel is not (Circle3d or Ellipse3d) ||
            (atEnd ? section.EndVertex : section.StartVertex) != vertex ||
            candidates is not [var first, var second] || first.Loop != second.Loop ||
            !face.Surface.ActiveSurfaceBounds.Contains(uv) ||
            !SurfaceCertification.TryReadGapSurfaceJet(face.Surface, uv.X, uv.Y, 1, out var surface))
            return null;

        var loop = GetLoop(face.Loops[first.Loop]);
        var a = ReadUses(first);
        var b = ReadUses(second);
        if (!(a.Out.Edge == b.Back.Edge && a.Out.IsReversed != b.Back.IsReversed ||
              b.Out.Edge == a.Back.Edge && b.Out.IsReversed != a.Back.IsReversed))
            return null;
        var slit = a.Out.Edge == b.Back.Edge ? a.Out.Edge : b.Out.Edge;
        if (slit is not { } slitId || GetRadialEdgeUses(slitId) is not [var left, var right] || left.Face != right.Face ||
            !ReferenceEquals(GetFace(left.Face), face) || left.IsUpper == right.IsUpper ||
            GetEdge(slitId).CurveLabel is not (Circle3d or Ellipse3d))
            return null;

        var normal = surface.U.Cross(surface.V);
        var point = GetVertex(vertex);
        var anchor = new RoundedVector3d(point.Point);
        var chart = Bounds2d.Empty.Include(uv);
        var zone = Math.Max(Tolerance, Math.Max(section.Tolerance, point.Tolerance));
        if (!(normal.IsFinite && normal.ScaledLength().Low > 0 && zone > 0 && 128 * zone < cylinder.Radius / 100) ||
            !TryArm(section, sectionTrim, atEnd, useEdgeClock: true, out var into) || !TryBoundary(a.Out, incoming: false, out var leftOut) ||
            !TryBoundary(a.Back, incoming: true, out var leftBack) || !TryBoundary(b.Out, incoming: false, out var rightOut) ||
            !TryBoundary(b.Back, incoming: true, out var rightBack) ||
            !HasConsistentModelSectorChart(face.Surface, chart, surface.U, surface.V))
            return null;

        // Include endpoint offsets from both the spatial and the lifted authored curves.
        var spread = Math.Max(into.TipGap, Math.Max(Math.Max(leftOut.TipGap, leftBack.TipGap),
            Math.Max(rightOut.TipGap, rightBack.TipGap)));
        var axis = new Interval(-spread, spread);
        var uncertainty = new RoundedVector3d(axis, axis, axis);
        var leftInside = Classify(leftOut, leftBack);
        var rightInside = Classify(rightOut, rightBack);
        return (leftInside, rightInside) switch { (true, false) => first, (false, true) => second, _ => null };

        (BrepTrim Out, BrepTrim Back) ReadUses(FaceSectionSector site) =>
            (loop.GetTrim(site.Trim), loop.GetTrim((site.Trim + loop.TrimCount - 1) % loop.TrimCount));

        bool TryBoundary(BrepTrim trim, bool incoming, out PairedSectorArm arm)
        {
            arm = default;
            if (trim.Edge is not { } id || trim.ParameterCurve is not { } parameters)
                return false;
            var edge = GetEdge(id);
            var decreasing = trim.IsReversed != incoming;
            if ((decreasing ? edge.EndVertex : edge.StartVertex) != vertex)
                return false;
            var tip = decreasing ? parameters.Evaluate(parameters.DomainEnd, SplineKnotSide.Left) : parameters.Evaluate(parameters.DomainStart);
            return double.Hypot(tip.X - uv.X, tip.Y - uv.Y) <= resolution / 8 &&
                TryArm(edge, parameters, decreasing, useEdgeClock: false, out arm);
        }

        bool TryArm(BrepEdge edge, ICurve3d trim, bool decreasing, bool useEdgeClock, out PairedSectorArm arm)
        {
            cancellationToken.ThrowIfCancellationRequested();
            arm = default;
            if (edge.Curve is not BSplineCurve { Degree: <= 5 } curve || edge.Tolerance > zone)
                return false;
            var range = edge.Interval;
            var start = decreasing ? range.Max : range.Min;
            var end = decreasing ? range.Min : range.Max;
            var sign = decreasing ? -1d : 1d;
            var side = decreasing ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (!CertifiedCurveSegments.TryGetPoint(curve, start, side, out var tip))
                return false;
            var tipGap = (tip - anchor).ScaledLength().High;
            var speed = curve.EvaluateWithDerivative(start, side).Derivative.Length;
            if (!(tipGap <= zone / 32 && speed > 0 && double.IsFinite(speed)))
                return false;
            var near = Math.FusedMultiplyAdd(sign, 64 * zone / speed, start);
            var far = Math.FusedMultiplyAdd(sign, 128 * zone / speed, start);
            if (!(sign * (near - start) > 0 && sign * (far - near) > 0 && sign * (end - far) > 0))
                return false;
            var span = SplineBasis.FindSpan(curve.Knots, curve.Degree, start, side);
            Interval prefix = new(Math.Min(start, far), Math.Max(start, far));
            if (!(decreasing ? far > curve.Knots[span] : far < curve.Knots[span + 1]) ||
                !CertifiedCurveSegments.TryGetPoint(curve, near, side, out var sampleA) ||
                !CertifiedCurveSegments.TryGetPoint(curve, far, side, out var sampleB) ||
                !SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, prefix, 1, out var jet))
                return false;
            var wholeDirection = jet.First * sign;
            var chord = sampleB - tip;
            if (!(wholeDirection.Dot(chord).Low > 0 && (sampleA - tip).ScaledLength().Low > 32 * zone &&
                  chord.ScaledLength().High < 256 * zone) ||
                !TryLiftArm(trim, range, near, far, side, useEdgeClock, out var lifted, out var liftedTip) ||
                (lifted.Near - sampleA).ScaledLength().High > zone / 32 ||
                (lifted.Far - sampleB).ScaledLength().High > zone / 32)
                return false;
            var liftTipGap = (liftedTip - anchor).ScaledLength().High;
            if (!(liftTipGap <= zone / 32))
                return false;
            var direction = ReadSpatialDirection(curve, prefix, jet.First) * sign;
            arm = new(Math.Max(tipGap, liftTipGap), new(sampleA, sampleB, direction), lifted);
            return true;
        }

        RoundedVector3d ReadSpatialDirection(BSplineCurve curve, Interval prefix, RoundedVector3d whole)
        {
            // The prefix stays in the departure knot span. A covering partition reduces
            // rational interval dependency while retaining derivatives over the entire prefix.
            const int pieces = 16;
            var derivative = default(RoundedVector3d);
            var pieceStart = prefix.Low;
            var width = prefix.High - prefix.Low;
            if (!(width > 0 && double.IsFinite(width)))
                return whole;
            for (var i = 1; i <= pieces; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var pieceEnd = i == pieces ? prefix.High :
                    Math.Clamp(Math.FusedMultiplyAdd(width, (double)i / pieces, prefix.Low), pieceStart, prefix.High);
                if (pieceStart == pieceEnd)
                    continue;
                if (!SurfaceCertification.TryReadGapCurveJet(curve, new(pieceStart, pieceEnd), 1,
                        SplineKnotSide.Right, out var piece))
                    return whole;
                derivative = pieceStart == prefix.Low ? piece.First :
                    new(derivative.X.Hull(piece.First.X), derivative.Y.Hull(piece.First.Y), derivative.Z.Hull(piece.First.Z));
                pieceStart = pieceEnd;
            }

            // Keep the existing enclosure if tighter bounds cannot be recovered.
            var x = Intersection(whole.X, derivative.X);
            var y = Intersection(whole.Y, derivative.Y);
            var z = Intersection(whole.Z, derivative.Z);
            return x.Low <= x.High && y.Low <= y.High && z.Low <= z.High ? new(x, y, z) : whole;

            static Interval Intersection(Interval a, Interval b) => new(Math.Max(a.Low, b.Low), Math.Min(a.High, b.High));
        }

        bool TryLiftArm(ICurve3d authored, ParameterInterval edgeRange, double near, double far,
            SplineKnotSide side, bool useEdgeClock, out ModelSectorArm lifted, out RoundedVector3d tip)
        {
            lifted = default;
            tip = default;
            var trimRange = useEdgeClock ? edgeRange : new ParameterInterval(authored.DomainStart, authored.DomainEnd);
            if (!(authored.DomainStart <= trimRange.Min && trimRange.Max <= authored.DomainEnd &&
                  trimRange.Length > 0 && double.IsFinite(trimRange.Length)))
                return false;
            while (authored is BoundedUvCurve bounded)
                authored = bounded.Source;
            var guide = authored switch
            {
                BSplineCurve or HomogeneousBSplineCurve => authored,
                BSplineCurve2d polynomial => polynomial.EmbeddedCurve,
                HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
                _ => null,
            };
            if (guide is null)
                return false;

            // An edge and an edge-use pcurve share intrinsic fractions of their own modeled intervals.
            // The section trim instead shares the spatial clock, as in InsertFaceSection's trace.
            var width = ((Interval)edgeRange.Max).TightSubtract(edgeRange.Min);
            var trimWidth = ((Interval)trimRange.Max).TightSubtract(trimRange.Min);
            var from = side == SplineKnotSide.Left ? trimRange.Max : trimRange.Min;
            var nearUv = Map(near);
            var farUv = Map(far);
            var prefix = farUv.Hull(from);
            var knots = guide is BSplineCurve cartesian ? cartesian.Knots : ((HomogeneousBSplineCurve)guide).Knots;
            var degree = guide is BSplineCurve polynomialGuide ? polynomialGuide.Degree : ((HomogeneousBSplineCurve)guide).Degree;
            var span = SplineBasis.FindSpan(knots, degree, from, side);
            if (!(prefix.Low >= knots[span] && prefix.High <= knots[span + 1] &&
                  nearUv.Low >= prefix.Low && nearUv.High <= prefix.High) ||
                !ReadLift(from, 0, side, out tip, out _) ||
                !ReadLift(nearUv, 0, SplineKnotSide.Right, out var a, out _) ||
                !ReadLift(farUv, 0, SplineKnotSide.Right, out var b, out _) ||
                !ReadLiftDirection(prefix, out var tangent))
                return false;
            var direction = tangent * (side == SplineKnotSide.Left ? -1 : 1);
            if (!(direction.Dot(b - tip).Low > 0 && (a - tip).ScaledLength().Low > 32 * zone &&
                  (b - tip).ScaledLength().High < 256 * zone))
                return false;
            lifted = new(a, b, direction);
            return true;

            Interval Map(double t) => edgeRange == trimRange ? t :
                ((Interval)t).TightSubtract(edgeRange.Min).TightDivide(width).TightMultiply(trimWidth).TightAdd(trimRange.Min);

            bool ReadLiftDirection(Interval range, out RoundedVector3d derivative)
            {
                derivative = default;
                var prefixWidth = range.High - range.Low;
                if (!(prefixWidth >= 0 && double.IsFinite(prefixWidth)))
                    return false;
                if (prefixWidth == 0)
                    return ReadLift(range, 1, SplineKnotSide.Right, out _, out derivative);

                // Enclose all derivatives on a covering partition. Evaluating the composed
                // rational jet over the whole prefix can lose the direction in interval dependency.
                const int pieces = 16;
                var pieceStart = range.Low;
                for (var i = 1; i <= pieces; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var pieceEnd = i == pieces ? range.High :
                        Math.Clamp(Math.FusedMultiplyAdd(prefixWidth, (double)i / pieces, range.Low), pieceStart, range.High);
                    if (pieceStart == pieceEnd)
                        continue;
                    if (!ReadLift(new(pieceStart, pieceEnd), 1, SplineKnotSide.Right, out _, out var part))
                        return false;
                    derivative = pieceStart == range.Low ? part :
                        new(derivative.X.Hull(part.X), derivative.Y.Hull(part.Y), derivative.Z.Hull(part.Z));
                    pieceStart = pieceEnd;
                }
                return true;
            }

            bool ReadLift(Interval parameter, int order, SplineKnotSide knotSide, out RoundedVector3d position,
                out RoundedVector3d derivative)
            {
                position = derivative = default;
                var domain = face.Surface.ActiveSurfaceBounds;
                if (!SurfaceCertification.TryReadGapCurveJet(guide, parameter, order, knotSide, out var coordinates) ||
                    coordinates.Position.X.Low < domain.Min.X || coordinates.Position.X.High > domain.Max.X ||
                    coordinates.Position.Y.Low < domain.Min.Y || coordinates.Position.Y.High > domain.Max.Y ||
                    !SurfaceCertification.TryReadGapSurfaceJet(face.Surface, coordinates.Position.X, coordinates.Position.Y, order, out var support))
                    return false;
                chart = chart.Include(new(coordinates.Position.X.Low, coordinates.Position.Y.Low))
                    .Include(new(coordinates.Position.X.High, coordinates.Position.Y.High));
                position = support.Position;
                derivative = order == 0 ? default : support.U * coordinates.First.X + support.V * coordinates.First.Y;
                return position.IsFinite && derivative.IsFinite;
            }
        }

        bool? Classify(PairedSectorArm outgoing, PairedSectorArm incoming)
        {
            if (ReadPairedModelSectorSide((outgoing.Space.Direction, into.Space.Direction, incoming.Space.Direction),
                    (outgoing.Lift.Direction, into.Lift.Direction, incoming.Lift.Direction), normal) is not { } initial ||
                ReadStep((outgoing.Space.Near, into.Space.Near, incoming.Space.Near),
                    (outgoing.Lift.Near, into.Lift.Near, incoming.Lift.Near)) != initial ||
                ReadStep((outgoing.Space.Far, into.Space.Far, incoming.Space.Far),
                    (outgoing.Lift.Far, into.Lift.Far, incoming.Lift.Far)) != initial)
                return null;
            return initial;
        }

        bool? ReadStep((RoundedVector3d From, RoundedVector3d Along, RoundedVector3d To) model,
            (RoundedVector3d From, RoundedVector3d Along, RoundedVector3d To) lift)
        {
            if (!Separated(model) || !Separated(lift))
                return null;
            return ReadPairedModelSectorSide((Secant(model.From), Secant(model.Along), Secant(model.To)),
                (Secant(lift.From), Secant(lift.Along), Secant(lift.To)), normal);

            RoundedVector3d Secant(RoundedVector3d sample) => sample - anchor - uncertainty;
            bool Separated((RoundedVector3d From, RoundedVector3d Along, RoundedVector3d To) samples) =>
                Apart(samples.From, samples.Along) && Apart(samples.Along, samples.To) && Apart(samples.From, samples.To);
        }

        bool Apart(RoundedVector3d a, RoundedVector3d b) => (a - b).ScaledLength().Low > 20 * zone;
    }

    internal static bool HasConsistentModelSectorChart(BSplineSurface support, Bounds2d chart,
        RoundedVector3d referenceU, RoundedVector3d referenceV)
    {
        var domain = support.ActiveSurfaceBounds;
        if (!chart.IsValid || !chart.Min.IsFinite || !chart.Max.IsFinite || !domain.Contains(chart.Min) || !domain.Contains(chart.Max))
            return false;
        Interval u = new(chart.Min.X, chart.Max.X);
        Interval v = new(chart.Min.Y, chart.Max.Y);
        if (HasPositionBreak(support.KnotsU, support.DegreeU, u) || HasPositionBreak(support.KnotsV, support.DegreeV, v) ||
            !SurfaceCertification.TryReadGapSurfaceJet(support, u, v, 1, out var jet, useDifferenceNets: true))
            return false;

        var normal = referenceU.Cross(referenceV);
        if (!(jet.U.Cross(jet.V).Dot(normal).Low > 0))
            return false;

        // Project onto rows dual to the reference tangents. Every matrix in this Jacobian enclosure,
        // including the mean along any UV segment in the rectangle, must have positive determinant.
        var rowU = referenceV.Cross(normal);
        var rowV = normal.Cross(referenceU);
        var uu = rowU.Dot(jet.U);
        var uv = rowU.Dot(jet.V);
        var vu = rowV.Dot(jet.U);
        var vv = rowV.Dot(jet.V);
        return uu.Low > 0 && vv.Low > 0 &&
            uu.TightMultiply(vv).Low > ((Interval)uv.Magnitude).TightMultiply(vu.Magnitude).High;

        static bool HasPositionBreak(ReadOnlySpan<double> knots, int degree, Interval range)
        {
            var end = knots.Length - degree - 1;
            for (var i = degree + 1; i < end && knots[i] <= range.High && knots[i] < knots[end]; i++)
                if (knots[i] >= range.Low && knots[i] == knots[i + degree])
                    return true;
            return false;
        }
    }

    internal static bool? ReadPairedModelSectorSide(
        (RoundedVector3d From, RoundedVector3d Along, RoundedVector3d To) model,
        (RoundedVector3d From, RoundedVector3d Along, RoundedVector3d To) lift, RoundedVector3d normal)
    {
        var side = ReadModelSectorSide(model.From, model.Along, model.To, normal);
        return side.HasValue && ReadModelSectorSide(lift.From, lift.Along, lift.To, normal) == side ? side : null;
    }

    internal static bool? ReadModelSectorSide(RoundedVector3d outgoing, RoundedVector3d into, RoundedVector3d incoming,
        RoundedVector3d normal)
    {
        var after = Side(outgoing, into);
        var before = Side(into, incoming);
        var order = Side(outgoing, incoming);
        if (after == 0)
            return before != 0 && order == -before && Opposite(outgoing, into) ? order < 0 : null;
        if (before == 0)
            return order == -after && Opposite(into, incoming) ? order < 0 : null;
        if (after == before)
            return after > 0;
        return order != 0 ? order < 0 : null;

        int Side(RoundedVector3d a, RoundedVector3d b)
        {
            var cross = a.Cross(b).Dot(normal);
            var margin = a.ScaledLength().TightMultiply(b.ScaledLength()).TightMultiply(normal.ScaledLength()).TightMultiply(.001).High;
            return cross.Low > margin ? 1 : cross.High < -margin ? -1 : 0;
        }

        static bool Opposite(RoundedVector3d a, RoundedVector3d b) =>
            a.Dot(b).High < -a.ScaledLength().TightMultiply(b.ScaledLength()).TightMultiply(.99).High;
    }

    private readonly record struct ModelSectorArm(RoundedVector3d Near, RoundedVector3d Far, RoundedVector3d Direction);

    private readonly record struct PairedSectorArm(double TipGap, ModelSectorArm Space, ModelSectorArm Lift);

    private readonly record struct FaceSectionSector(int Loop, int Trim);
}
