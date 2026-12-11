// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two end loops and the exact seam continuation in SolidCore #21938.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record FlatShaftRail(BrepEdgeId Id, ICurve3d OwnerTrim, ICurve3d RoundTrim);
    private sealed record FlatShaftRib(BrepEdgeId Id, BrepEdge Edge, ICurve3d CapTrim, ICurve3d RoundTrim);

    internal static bool TryRoundOpenShaftFlatEnd(Brep body, BrepEdgeId selected, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace, CancellationToken cancellationToken = default)
    {
        result = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!TryPrepareOpenShaftFlatEndGeometry(body, selected, radius, tolerance, out var geometry, cancellationToken) ||
                !TryCloseFlatShaftRound(body, geometry, tolerance, cancellationToken, out result))
                return false;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryCloseFlatShaftRound(Brep body, OpenShaftFlatEndGeometry geometry, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var band = geometry.Round.Surface;
        var domain = band.ActiveSurfaceBounds;
        var firstCylinderVertex = new BrepVertexId(body.Vertices.Length);
        var lastCylinderVertex = new BrepVertexId(body.Vertices.Length + 1);
        var firstRib = MakeRib(geometry.First, firstCylinderVertex, new(body.Edges.Length + 1));
        var lastRib = MakeRib(geometry.Last, lastCylinderVertex, new(body.Edges.Length + 2));
        var firstCylinder = geometry.First.Trace.FirstTrim.Evaluate(firstRib.Edge.Interval.Min);
        var lastCylinder = geometry.Last.Trace.FirstTrim.Evaluate(lastRib.Edge.Interval.Min);
        var firstWall = geometry.First.Trace.FirstTrim.Evaluate(firstRib.Edge.Interval.Max, SplineKnotSide.Left);
        var lastWall = geometry.Last.Trace.FirstTrim.Evaluate(lastRib.Edge.Interval.Max, SplineKnotSide.Left);
        var magnitude = body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude);
        var roundoff = CertifiedGeometry.Gamma(1024) * Math.Max(1, magnitude);
        if (!(roundoff <= tolerance / 16 && firstCylinder.X < lastCylinder.X && firstWall.X < lastWall.X) ||
            firstCylinder.Y != domain.V.Min || lastCylinder.Y != domain.V.Min ||
            firstWall.Y != domain.V.Max || lastWall.Y != domain.V.Max)
            return false;

        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        var moved = new List<BrepVertexId>(5)
        {
            geometry.First.OriginalCorner, geometry.Last.OriginalCorner, firstCylinderVertex, lastCylinderVertex
        };
        if (!MoveOld(geometry.First.OriginalCorner, firstRib.Edge.Curve.Evaluate(firstRib.Edge.Interval.Max, SplineKnotSide.Left)) ||
            !MoveOld(geometry.Last.OriginalCorner, lastRib.Edge.Curve.Evaluate(lastRib.Edge.Interval.Max, SplineKnotSide.Left)))
            return false;
        vertices[firstCylinderVertex.Index] = new(firstRib.Edge.Curve.Evaluate(firstRib.Edge.Interval.Min));
        vertices[lastCylinderVertex.Index] = new(lastRib.Edge.Curve.Evaluate(lastRib.Edge.Interval.Min));
        edges[firstRib.Id.Index] = firstRib.Edge;
        edges[lastRib.Id.Index] = lastRib.Edge;

        var edited = new HashSet<BrepEdgeId>();
        if (!Clip(geometry.Chord, geometry.First.OriginalCorner, geometry.First.OriginalCorner, geometry.First.ChordRemainder) ||
            !Clip(geometry.Chord, geometry.Last.OriginalCorner, geometry.Last.OriginalCorner, geometry.Last.ChordRemainder) ||
            !Clip(geometry.First.Rim, geometry.First.OriginalCorner, firstCylinderVertex, geometry.First.RimRemainder) ||
            !Clip(geometry.Last.Rim, geometry.Last.OriginalCorner, lastCylinderVertex, geometry.Last.RimRemainder))
            return false;

        var ranges = new ParameterInterval(firstCylinder.X, lastCylinder.X);
        var originalCylinder = body.GetFace(geometry.Cylinder);
        if (!ReadFlatShaftOwnerFoot(body, geometry.Cylinder, geometry.First.Rim, geometry.First.OriginalCorner,
                geometry.First.RimRemainder, out var nearFoot) ||
            !ReadFlatShaftOwnerFoot(body, geometry.Cylinder, geometry.Last.Rim, geometry.Last.OriginalCorner,
                geometry.Last.RimRemainder, out var farFoot))
            return false;
        var cylinderRails = new List<FlatShaftRail>(2);
        if (geometry.Guides is [var single])
        {
            if (!AddCylinderRail(single, geometry.First.OriginalCorner, geometry.Last.OriginalCorner, firstCylinderVertex,
                    lastCylinderVertex, ranges, nearFoot, farFoot, splitAtSeam: false))
                return false;
        }
        else
        {
            var originalSeam = body.GetEdge(geometry.Seam);
            var top = body.GetFace(geometry.Top);
            var topRim = body.GetEdge(body.GetLoop(top.Loops[0]).Edges[0].Edge);
            if (topRim.StartVertex is not { } topVertex || originalSeam.StartVertex is not { } a ||
                originalSeam.EndVertex is not { } b || (a == topVertex) == (b == topVertex))
                return false;
            var join = a == topVertex ? b : a;
            if (!TryFindFlatShaftSeamStation(body, geometry, join, ranges, roundoff, out var u, out var clock, out var seamPoint) ||
                !MoveOld(join, seamPoint) ||
                !Clip(geometry.Seam, join, join, a == join ? new(clock, originalSeam.Interval.Max) : new(originalSeam.Interval.Min, clock)))
                return false;
            var occurrences = body.GetRadialEdgeUses(geometry.Seam);
            var firstGuide = geometry.Guides.Single(id => IsEnd(body.GetEdge(id), geometry.First.OriginalCorner));
            var lastGuide = geometry.Guides.Single(id => IsEnd(body.GetEdge(id), geometry.Last.OriginalCorner));
            var ends = new Point3d[occurrences.Length];
            for (var i = 0; i < ends.Length; i++)
            {
                var use = occurrences[i];
                var trim = body.GetLoop(originalCylinder.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (trim is null)
                    return false;
                ends[i] = trim.Evaluate(clock);
            }
            var nearSeam = ends.MinBy(point => Math.Abs(point.X - nearFoot.X));
            var farSeam = ends.MinBy(point => Math.Abs(point.X - farFoot.X));
            if (nearSeam == farSeam ||
                !AddCylinderRail(firstGuide, geometry.First.OriginalCorner, join, firstCylinderVertex, join, new(ranges.Min, u),
                    nearFoot, nearSeam, splitAtSeam: true) ||
                !AddCylinderRail(lastGuide, join, geometry.Last.OriginalCorner, join, lastCylinderVertex, new(u, ranges.Max),
                    farSeam, farFoot, splitAtSeam: true))
                return false;
            moved.Add(join);
        }

        var wall = body.GetFace(geometry.Wall);
        var wallClock = new ParameterInterval(firstWall.X, lastWall.X);
        var wallCurve = band.CreateIsoCurveAtV(domain.V.Max, wallClock);
        var plane = wall.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(wall.Surface, relativeTolerance: 0);
        if (plane is null || SurfaceParameterCurves.OnPlane(plane, wallCurve, wallClock) is not HomogeneousBSplineCurve2d wallTrim ||
            !Brep.TryBoundRoundUnderBoxCornerPlanarLift(wall, wallCurve, wallTrim, wallClock, tolerance, out var wallLift) ||
            !(wallLift <= tolerance))
            return false;
        var wallRailId = new BrepEdgeId(body.Edges.Length);
        edges[wallRailId.Index] = new(wallCurve, wallClock, geometry.First.OriginalCorner, geometry.Last.OriginalCorner);

        var roundLoop = new BrepLoopId(body.Loops.Length);
        var newFace = new BrepFaceId(body.Faces.Length);
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        var wallLoop = wall.Loops[0];
        var cylinderLoop = originalCylinder.Loops[0];
        var bottomLoop = body.GetFace(geometry.Bottom).Loops[0];
        if (!RewriteCylinder() || !RewriteWall() || !RewriteBottom())
            return false;
        var wallRoundTrim = IsoTrim(wallClock, domain.V.Max);
        BrepEdgeUse[] bandBoundary =
        [
            .. cylinderRails.Select(rail => new BrepEdgeUse(rail.Id, false, rail.RoundTrim)),
            new(lastRib.Id, false, lastRib.RoundTrim),
            new(wallRailId, true, wallRoundTrim),
            new(firstRib.Id, true, firstRib.RoundTrim)
        ];
        loops[roundLoop.Index] = new(bandBoundary);

        var shells = body.Shells.ToArray();
        bool? faceReversed = null;
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = shells[i];
            var reversed = Direction(shell, geometry.Wall, wallLoop, wallRailId) == UseDirection(roundLoop, wallRailId);
            if (cylinderRails.Any(rail => Direction(shell, geometry.Cylinder, cylinderLoop, rail.Id) ==
                        (reversed ^ UseDirection(roundLoop, rail.Id))) ||
                Direction(shell, geometry.Bottom, bottomLoop, firstRib.Id) == (reversed ^ UseDirection(roundLoop, firstRib.Id)) ||
                Direction(shell, geometry.Bottom, bottomLoop, lastRib.Id) == (reversed ^ UseDirection(roundLoop, lastRib.Id)))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                faceReversed = reversed;
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(newFace, reversed)], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (faceReversed is not { } firstSideReversed)
            return false;
        BrepFace[] faces = [.. body.Faces, new(band, [roundLoop], firstSideReversed, surfaceLabel: geometry.Round.Definition)];
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (geometry.Guides.Contains(id) || body.GetAuthoredRadialUses(i) is not { } uses)
                continue;
            radial[i] = Array.ConvertAll(uses, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var index = Enumerable.Range(0, loop.TrimCount)
                    .Single(j => loop.GetTrim(j).Edge == id && loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = index };
            });
        }
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, moved.ToArray(), roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!KeepsExactCertificates(candidate) || !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        FlatShaftRib MakeRib(OpenShaftFlatEndSection section, BrepVertexId cylinderVertex, BrepEdgeId id)
        {
            var curve = section.Trace.Curve;
            return new(id, new(curve, new(curve.DomainStart, curve.DomainEnd), cylinderVertex, section.OriginalCorner),
                section.Trace.SecondTrim, section.Trace.FirstTrim);
        }

        bool MoveOld(BrepVertexId id, Point3d point)
        {
            var vertex = body.GetVertex(id);
            if (vertex.MassAttribute is not null || !point.IsFinite)
                return false;
            vertices[id.Index] = vertex with { Point = point };
            return true;
        }

        bool Clip(BrepEdgeId id, BrepVertexId oldVertex, BrepVertexId newVertex, ParameterInterval proposed)
        {
            var edge = edges[id.Index];
            var a = Math.Max(edge.Interval.Min, proposed.Min);
            var b = Math.Min(edge.Interval.Max, proposed.Max);
            if (!(a < b) || !IsEnd(edge, oldVertex))
                return false;
            var start = edge.StartVertex == oldVertex;
            edges[id.Index] = edge with { Interval = new(a, b), StartVertex = start ? newVertex : edge.StartVertex,
                EndVertex = start ? edge.EndVertex : newVertex };
            edited.Add(id);
            return true;
        }

        bool AddCylinderRail(BrepEdgeId id, BrepVertexId originalStart, BrepVertexId originalEnd, BrepVertexId start,
            BrepVertexId end, ParameterInterval window, Point3d a, Point3d b, bool splitAtSeam)
        {
            token.ThrowIfCancellationRequested();
            var original = body.GetEdge(id);
            if (original.StartVertex != originalStart || original.EndVertex != originalEnd ||
                !TryFitFlatShaftCylinderRail(originalCylinder, band, window, a, b, splitAtSeam, tolerance, roundoff, token,
                    out var curve, out var ownerTrim))
                return false;
            var edge = new BrepEdge(curve, window, start, end);
            edges[id.Index] = edge;
            cylinderRails.Add(new(id, ownerTrim, IsoTrim(window, domain.V.Min)));
            return true;
        }

        bool RewriteCylinder()
        {
            var rewritten = new List<BrepEdgeUse>();
            foreach (var use in body.GetLoop(cylinderLoop).Edges)
            {
                var replacement = cylinderRails.SingleOrDefault(rail => rail.Id == use.Edge);
                rewritten.Add(replacement is not null ? use with { ParameterCurve = replacement.OwnerTrim } : Hold(use));
            }
            if (!Connected(rewritten))
                return false;
            loops[cylinderLoop.Index] = new(rewritten.ToArray());
            return true;
        }

        bool RewriteWall()
        {
            var source = body.GetLoop(wallLoop).Edges.ToArray();
            var slots = source.Where(use => geometry.Guides.Contains(use.Edge)).ToArray();
            if (slots.Length != geometry.Guides.Length || slots.Any(use => use.IsReversed != slots[0].IsReversed))
                return false;
            var chord = source.Single(use => use.Edge == geometry.Chord);
            BrepEdgeUse[] rewritten = [new(wallRailId, slots[0].IsReversed, wallTrim), Hold(chord)];
            if (!Connected(rewritten))
                return false;
            loops[wallLoop.Index] = new(rewritten);
            return true;
        }

        bool RewriteBottom()
        {
            var held = body.GetLoop(bottomLoop).Edges.ToArray().Select(Hold).ToArray();
            var rewritten = new List<BrepEdgeUse>(held.Length + 2);
            for (var i = 0; i < held.Length; i++)
            {
                var use = held[i];
                rewritten.Add(use);
                var tail = Tip(use, tail: true);
                var next = Tip(held[(i + 1) % held.Length], tail: false);
                if (tail == next)
                    continue;
                var rib = new[] { firstRib, lastRib }.SingleOrDefault(cut =>
                    (cut.Edge.StartVertex, cut.Edge.EndVertex) == (tail, next) ||
                    (cut.Edge.EndVertex, cut.Edge.StartVertex) == (tail, next));
                if (rib is null)
                    return false;
                rewritten.Add(new(rib.Id, rib.Edge.EndVertex == tail, rib.CapTrim));
            }
            if (rewritten.Count != held.Length + 2 || !Connected(rewritten))
                return false;
            loops[bottomLoop.Index] = new(rewritten.ToArray());
            return true;
        }

        BrepEdgeUse Hold(BrepEdgeUse use)
        {
            if (!edited.Contains(use.Edge))
                return use;
            var basis = use.ParameterCurve;
            while (basis is BoundedUvCurve bounded)
                basis = bounded.Source;
            return use with { ParameterCurve = new BoundedUvCurve(basis, edges[use.Edge.Index].Interval) };
        }

        bool Connected(IReadOnlyList<BrepEdgeUse> uses)
        {
            for (var i = 0; i < uses.Count; i++)
                if (Tip(uses[i], tail: true) is not { } tail || Tip(uses[(i + 1) % uses.Count], tail: false) != tail)
                    return false;
            return uses.Count > 1;
        }

        BrepVertexId? Tip(BrepEdgeUse use, bool tail)
        {
            var edge = edges[use.Edge.Index];
            return tail != use.IsReversed ? edge.EndVertex : edge.StartVertex;
        }

        bool UseDirection(BrepLoopId loop, BrepEdgeId id) => loops[loop.Index].Edges.ToArray()
            .Single(use => use.Edge == id).IsReversed;

        bool Direction(BrepShell shell, BrepFaceId face, BrepLoopId loop, BrepEdgeId id) =>
            shell.Faces.ToArray().Single(use => use.Face == face).IsReversed ^ UseDirection(loop, id);

        bool KeepsExactCertificates(Brep candidate)
        {
            // The original paired lifts remain valid on exactly the retained subintervals.
            foreach (var id in edited)
            {
                var old = body.GetEdge(id);
                var held = candidate.GetEdge(id);
                if (!ReferenceEquals(old.Curve, held.Curve) || !held.Interval.IsContainedBy(old.Interval))
                    return false;
                var originalUses = body.GetRadialEdgeUses(id);
                var retainedUses = candidate.GetRadialEdgeUses(id).ToArray();
                if (originalUses.Length != retainedUses.Length)
                    return false;
                foreach (var original in originalUses)
                {
                    var match = retainedUses.Single(use => use.Face == original.Face && use.LoopIndex == original.LoopIndex &&
                        use.IsUpper == original.IsUpper);
                    var face = body.GetFace(original.Face);
                    var oldTrim = body.GetLoop(face.Loops[original.LoopIndex]).GetTrim(original.TrimIndex).ParameterCurve;
                    var newTrim = candidate.GetLoop(face.Loops[match.LoopIndex]).GetTrim(match.TrimIndex).ParameterCurve;
                    while (oldTrim is BoundedUvCurve bounded)
                        oldTrim = bounded.Source;
                    if (newTrim is not BoundedUvCurve retained || !ReferenceEquals(retained.Source, oldTrim) ||
                        !held.Interval.HasSameBounds(retained.DomainStart, retained.DomainEnd) ||
                        !ReferenceEquals(face, candidate.GetFace(original.Face)))
                        return false;
                }
            }
            foreach (var rail in cylinderRails)
                if (!HasNewUse(rail.Id, geometry.Cylinder, rail.OwnerTrim) || !HasNewUse(rail.Id, newFace, rail.RoundTrim))
                    return false;
            return HasNewUse(wallRailId, geometry.Wall, wallTrim) && HasNewUse(wallRailId, newFace, wallRoundTrim) &&
                HasNewUse(firstRib.Id, geometry.Bottom, firstRib.CapTrim) && HasNewUse(firstRib.Id, newFace, firstRib.RoundTrim) &&
                HasNewUse(lastRib.Id, geometry.Bottom, lastRib.CapTrim) && HasNewUse(lastRib.Id, newFace, lastRib.RoundTrim);

            bool HasNewUse(BrepEdgeId id, BrepFaceId owner, ICurve3d parameters)
            {
                var twins = candidate.GetRadialEdgeUses(id);
                if (twins is not [var a, var b] || a.Face == b.Face || a.Face != owner && b.Face != owner)
                    return false;
                var use = a.Face == owner ? a : b;
                var face = candidate.GetFace(owner);
                var actual = candidate.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                return actual.Edge == id && actual.IsReversed == use.IsUpper && ReferenceEquals(actual.ParameterCurve, parameters) &&
                    candidate.GetEdge(id).Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd);
            }
        }
    }

    private static bool TryFindFlatShaftSeamStation(Brep body, OpenShaftFlatEndGeometry geometry, BrepVertexId join,
        ParameterInterval range, double roundoff, out double guideClock, out double seamClock, out Point3d point)
    {
        guideClock = seamClock = 0;
        point = default;
        var face = body.GetFace(geometry.Cylinder);
        if (face.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var axis = label.Frame.ZAxis;
        var offset = body.GetVertex(join).Point.OffsetFrom(label.Frame.Origin);
        if (!axis.Cross(offset).TryNormalizeDirection(out var normal))
            return false;
        var rail = geometry.Round.CreateFirstRail();
        if (rail.IntersectPlane(new Plane3d(label.Frame.Origin, normal), range) is not [var contact] || contact.IsRange ||
            !(range.Min < contact.Parameters.Min && contact.Parameters.Min < range.Max))
            return false;
        var seam = body.GetEdge(geometry.Seam);
        if (seam.Curve.SolvePoint(contact.Point, new(CurvePointQuery.Intersect, roundoff / 8), seam.Interval) is not [var hit] ||
            hit.IsRange || !(seam.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < seam.Interval.Max) ||
            !CurveGapQueries.TryBoundPointDistance(contact.Point, hit.Point, out var gap) || !(gap <= roundoff / 8))
            return false;
        var station = contact.Parameters.Min;
        // A plane root can round one representable clock past an existing section knot.
        // Splitting there would form a stationary one-ULP end piece on one of the rails.
        // Reuse the knot only when the entire intervening positive-weight hull fits the
        // original seam contact's arithmetic zone. Keep the original seam clock and point.
        var before = Math.BitDecrement(station);
        var after = Math.BitIncrement(station);
        var knots = rail.Knots;
        var hasBefore = before > range.Min && knots.Contains(before);
        var hasAfter = after < range.Max && knots.Contains(after);
        if (!knots.Contains(station) && hasBefore != hasAfter)
        {
            var knot = hasBefore ? before : after;
            var cell = rail.Extract(new ParameterInterval(station, knot));
            var withinSeam = true;
            foreach (var control in cell.ControlPoints)
                if (!CurveGapQueries.TryBoundPointDistance(control, hit.Point, out var distance) || !(distance <= roundoff / 8))
                {
                    withinSeam = false;
                    break;
                }
            if (withinSeam)
                station = knot;
        }
        (guideClock, seamClock, point) = (station, hit.Parameters.Min, hit.Point);
        return true;
    }

    private static bool ReadFlatShaftOwnerFoot(Brep body, BrepFaceId faceId, BrepEdgeId id, BrepVertexId vertex,
        ParameterInterval retained, out Point3d foot)
    {
        foot = default;
        var use = body.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == faceId);
        var face = body.GetFace(faceId);
        var old = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        if (old is null)
            return false;
        foot = old.Evaluate(body.GetEdge(id).StartVertex == vertex ? retained.Min : retained.Max);
        return foot.IsFinite;
    }

    private static bool TryFitFlatShaftCylinderRail(BrepFace cylinder, BSplineSurface band, ParameterInterval clock,
        Point3d first, Point3d last, bool seamEnd, double tolerance, double roundoff, CancellationToken token,
        [NotNullWhen(true)] out BSplineCurve? curve, [NotNullWhen(true)] out ICurve3d? trim)
    {
        const int maximumRailControls = 1201;
        trim = null;
        var rail = band.CreateIsoCurveAtV(band.ActiveSurfaceBounds.V.Min, clock);
        curve = rail;
        var original = cylinder.ModeledDomain ?? cylinder.Surface.ActiveSurfaceBounds;
        var angular = new ParameterInterval(first.X, last.X);
        // Keep the split projection on its original side of the seam. The computed spatial foot
        // can round one angular ULP beyond the authored rim ordinate. Let the projection reach
        // that station and bind its result to the exact old ordinate before proving the lift.
        if (seamEnd)
        {
            if ((angular.Min == original.U.Min) == (angular.Max == original.U.Max))
                return false;
            angular = new(Math.Max(original.U.Min, Math.BitDecrement(angular.Min)),
                Math.Min(original.U.Max, Math.BitIncrement(angular.Max)));
        }
        else
            angular = new(Math.Max(original.U.Min, angular.Min - angular.Length / 128),
                Math.Min(original.U.Max, angular.Max + angular.Length / 128));
        var fitting = new Bounds2d(angular, original.V);
        if (!TryPropose(tolerance / (seamEnd ? 8 : 4), out var polynomial))
            return false;
        // A single continuous rail around the back of the shaft spans several original
        // chart cells. Allow a coarser proposal to stay within the original work budget.
        // It must still meet the same whole-clock lifted tolerance below.
        if (polynomial.ControlPoints.Length > maximumRailControls &&
            (seamEnd || !TryPropose(tolerance, out polynomial) || polynomial.ControlPoints.Length > maximumRailControls))
            return false;
        if (!polynomial.EmbeddedCurve.TryToBSplineCurve(out var fitted) ||
            !Near(fitted.ControlPoints[0], first, roundoff) || !Near(fitted.ControlPoints[^1], last, roundoff))
            return false;
        var boundTrim = WithOpenTrimEnds(fitted, first, last);
        if (Certifies(boundTrim))
        {
            trim = boundTrim;
            return true;
        }

        // Keep the identical polynomial controls and knots in their UV form so the
        // lift can use the cylinder-specific Taylor proof at very short end cells.
        var planarTrim = BSplineCurve2d.FromPolynomialFit(boundTrim);
        if (!Certifies(planarTrim))
            return false;
        trim = planarTrim;
        return true;

        bool TryPropose(double reach, [NotNullWhen(true)] out BSplineCurve2d? proposed)
        {
            token.ThrowIfCancellationRequested();
            proposed = SurfaceParameterCurves.TryFit(cylinder.Surface, new(rail, clock), out var projected, reach, fitting)
                ? projected as BSplineCurve2d : null;
            return proposed is not null;
        }

        bool Certifies(ICurve3d parameters) =>
            CurveGapQueries.TryBoundLiftGapInDomain(rail, parameters, cylinder.Surface, original, clock,
                tolerance, token, out var lift, allowPolynomialTaylor: true, usePolynomialPieces: true) && lift <= tolerance;
    }

    private static bool IsEnd(BrepEdge edge, BrepVertexId vertex) =>
        edge.StartVertex == vertex || edge.EndVertex == vertex;

    private static BSplineCurve2d IsoTrim(ParameterInterval clock, double v) =>
        new(1, [new(clock.Min, v), new(clock.Max, v)], [clock.Min, clock.Min, clock.Max, clock.Max]);
}
