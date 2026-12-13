// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified independent Ends in blend_corner/separate_ends.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PostFootArmTopology(PostFootSeparateEnd End, PostFootFarCap Far,
        BrepLoopId FloorLoop, BrepLoopId WallLoop, BrepLoopId OpeningLoop, BrepLoopId FarLoop,
        BrepEdgeId WallRail, BrepEdgeId OpeningArc, BrepEdgeId FarArc, BrepLoop RoundLoop, PostFootChamferArm? Chamfer);

    internal bool TryAssemblePostFootSeparateEnds(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added)
    {
        rounded = null;
        added = [];
        token.ThrowIfCancellationRequested();
        try
        {
            if (!TryPreparePostFootSeparateEnds(first, second, tolerance, token, out var geometry))
                return false;
            if (TryCertifyPostFootEndCorridor(geometry, tolerance, token, out var corridor))
                return TryClosePostFootSeparateEnds(geometry, corridor, tolerance, token, out rounded, out added);
            return TryCertifyPostFootPlacedEndCorridor(geometry, tolerance, token, out corridor) &&
                TryClosePostFootSeparateEnds(geometry, corridor, tolerance, token, out rounded, out added, placed: true);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    internal bool TryProvePostFootRimFit(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? retry,
        out (BrepEdgeId Edge, Point3d EdgeMidpoint, double FitRadius) fit)
    {
        retry = null;
        fit = default;
        token.ThrowIfCancellationRequested();
        try
        {
            if (!TryPreparePostFootEndGeometry(first, second, tolerance, token, measureRimLimit: true,
                    out var geometry, out var limit))
                return false;

            var edge = GetEdge(limit.Edge);
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            if (!midpoint.IsFinite)
                return false;
            if (limit.Placed)
            {
                // Return only a radius that the ordinary operation builds on these original charts.
                if (!TryAssemblePostFootSeparateEnds(new(first.Edge, limit.Radius), new(second.Edge, limit.Radius), tolerance,
                        token, out retry, out _))
                    return false;
            }
            else if (!TryCertifyPostFootEndCorridor(geometry, tolerance, token, out var corridor) ||
                     !TryClosePostFootSeparateEnds(geometry, corridor, tolerance, token, out retry, out _))
                return false;
            token.ThrowIfCancellationRequested();
            fit = (limit.Edge, midpoint, limit.Radius);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryClosePostFootSeparateEnds(PostFootSeparateEnds geometry, PostFootEndCorridor corridor,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added, bool placed = false) =>
        TryClosePostFootSeparateEndSections(geometry, corridor, null, tolerance, token, out rounded, out added, placed);

    private bool TryClosePostFootSeparateEndSections(PostFootSeparateEnds geometry, PostFootEndCorridor corridor, PostFootChamferSections? chamfer,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added, bool placed)
    {
        rounded = null;
        added = [];
        var at = geometry.Corner;
        var post = geometry.PostCorner;
        if (post.Length is not (1 or 2) || placed && post.Length == 1)
            return false;
        var lowerPost = post[0];
        var retainedPost = post[^1];
        var retiresLowerPost = post.Length == 2;
        if (ReadOpposite(lowerPost, at) is not { } originalWaypoint ||
            retiresLowerPost && (ReadOpposite(retainedPost, originalWaypoint) is null ||
                !HasOnlyIncidences(originalWaypoint, [lowerPost, retainedPost])) ||
            ReadOpposite(geometry.First.Guide, at) is not { } firstFar ||
            ReadOpposite(geometry.Second.Guide, at) is not { } secondFar ||
            new[] { at, originalWaypoint, firstFar, secondFar }.Distinct().Count() != 4 ||
            !HasOnlyIncidences(firstFar, [geometry.First.Guide, corridor.First.FloorStop, corridor.First.WallStop]) ||
            !HasOnlyIncidences(secondFar, [geometry.Second.Guide, corridor.Second.FloorStop, corridor.Second.WallStop]) ||
            !HasOnlyIncidences(at, [geometry.First.Guide, geometry.Second.Guide, lowerPost,
                geometry.OpeningCorner, geometry.First.OpeningRim, geometry.Second.OpeningRim]))
            return false;

        var first = geometry.First;
        var second = geometry.Second;
        if (first.Floor != second.Floor || new[] { first.Floor, first.Wall, second.Wall, first.OpeningWall,
                second.OpeningWall, corridor.First.Face, corridor.Second.Face }.Distinct().Count() != 7)
            return false;
        // These source slots are retired and reused for geometrically different entities.
        if (new[] { firstFar, secondFar }.Any(id => GetVertex(id).MassAttribute is not null) ||
            new[] { first.Guide, second.Guide }.Any(id => GetEdge(id).MassAttribute is not null) ||
            retiresLowerPost && (GetVertex(originalWaypoint).MassAttribute is not null || GetEdge(lowerPost).MassAttribute is not null))
            return false;

        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var loops = _loops.ToList();
        var faces = _faces.ToList();
        var replacements = new Dictionary<(BrepLoopId Loop, int Slot), BrepTrim[]>();
        var clipped = new HashSet<BrepEdgeId>();
        var created = new HashSet<BrepEdgeId> { first.Guide, second.Guide };
        var common = first.Patch.SecondRail.Start;
        if (common.OffsetFrom(second.Patch.SecondRail.Start).Length > tolerance / 8 ||
            !TryStation(retainedPost, common, out var postStation))
            return false;

        var seam = new LineSegment3d(GetVertex(at).Point, common).ToBSplineCurve();
        BrepVertexId waypoint;
        BrepEdgeId openingSeam;
        if (retiresLowerPost)
        {
            // The common section ends past the original intermediate node. Reuse the two retired slots.
            waypoint = originalWaypoint;
            openingSeam = lowerPost;
            vertices[waypoint.Index] = new(common) { Tolerance = tolerance };
            edges[openingSeam.Index] = MakeEdge(seam, at, waypoint);
            created.Add(openingSeam);
        }
        else
        {
            // The common section ends inside the first post edge. Keep its far node and both
            // original wall trims, and add the separate seam of the two opening walls.
            waypoint = AddVertex(common);
            openingSeam = AddEdge(seam, at, waypoint);
        }
        if (!Clip(retainedPost, retiresLowerPost ? originalWaypoint : at, waypoint, postStation) ||
            !BuildArm(first, chamfer?.First.Far ?? corridor.First, firstFar, chamfer?.First, out var a) ||
            !BuildArm(second, chamfer?.Second.Far ?? corridor.Second, secondFar, chamfer?.Second, out var b))
            return false;

        // Apply edits in natural loop order. The floor passes the old corner twice, so two
        // distinct original guide occurrences are replaced without walking by coincident points.
        var retainedSlots = new Dictionary<(BrepLoopId Loop, int Slot), int>();
        for (var loopIndex = 0; loopIndex < _loops.Length; loopIndex++)
        {
            token.ThrowIfCancellationRequested();
            BrepLoopId id = new(loopIndex);
            var original = _loops[loopIndex];
            var rewritten = new List<BrepTrim>();
            var changed = false;
            for (var slot = 0; slot < original.TrimCount; slot++)
            {
                var trim = original.GetTrim(slot);
                if (replacements.TryGetValue((id, slot), out var inserts))
                {
                    changed = true;
                    foreach (var insert in inserts)
                    {
                        if (!AppendTrim(insert, id, slot, trim.Edge == insert.Edge))
                            return false;
                    }
                }
                else if (!AppendTrim(trim, id, slot, retained: true))
                    return false;
            }
            if (changed)
            {
                if (rewritten.Count < 3 || !Closes(rewritten))
                    return false;
                loops[loopIndex] = new(rewritten.ToArray());
            }

            bool AppendTrim(BrepTrim trim, BrepLoopId loop, int slot, bool retained)
            {
                if (retained && trim.Edge is { } edge && !created.Contains(edge))
                    retainedSlots.Add((loop, slot), rewritten.Count);
                if (trim.Edge is { } clippedId && clipped.Contains(clippedId))
                {
                    if (trim.ParameterCurve is not { } parameters)
                        return false;
                    var source = parameters is BoundedUvCurve bounded ? bounded.Source : parameters;
                    trim = trim with { ParameterCurve = new BoundedUvCurve(source, edges[clippedId.Index].Interval) };
                    changed = true;
                }
                rewritten.Add(trim);
                return true;
            }
        }

        var shellCopies = _shells.ToArray();
        var firstId = new BrepFaceId(faces.Count);
        var secondId = new BrepFaceId(faces.Count + 1);
        (bool First, bool Second)? material = null;
        (bool First, bool Second)? exterior = null;
        for (var i = 0; i < shellCopies.Length; i++)
        {
            var shell = shellCopies[i];
            if (!shell.Faces.ToArray().Any(use => use.Face == first.Floor))
                continue;
            if (!TryRoundOrientation(shell, a, out var firstReverse) || !TryRoundOrientation(shell, b, out var secondReverse))
                return false;
            var region = GetRegion(shell.Region);
            if (region.IsExterior && exterior is null)
                exterior = (firstReverse, secondReverse);
            else if (!region.IsVoid && material is null)
                material = (firstReverse, secondReverse);
            else
                return false;
            shellCopies[i] = new(shell.Region,
                [.. shell.Faces, new(firstId, firstReverse), new(secondId, secondReverse)], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (material is not { } inside || exterior is not { } outside || inside.First == outside.First || inside.Second == outside.Second)
            return false;
        AddSectionFace(a, inside.First);
        AddSectionFace(b, inside.Second);

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < _edges.Length; i++)
        {
            if (created.Contains(new(i)) || GetAuthoredRadialUses(i) is not { } source)
                continue;
            radial[i] = Array.ConvertAll(source, use => use with
            {
                TrimIndex = retainedSlots[(GetFace(use.Face).Loops[use.LoopIndex], use.TrimIndex)],
            });
        }
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shellCopies, _regions,
            radial, tolerance: Tolerance).ReanchorAuthoredRadialUses(token);
        if (!VerifyClocks(result) || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        rounded = result;
        added = [firstId, secondId];
        return true;

        bool BuildArm(PostFootSeparateEnd end, PostFootFarCap far, BrepVertexId oldFar, PostFootChamferArm? facet,
            [NotNullWhen(true)] out PostFootArmTopology? arm)
        {
            arm = null;
            if (!TryLocate(end.Floor, end.Guide, out var floorUse) || !TryLocate(end.Wall, end.Guide, out var wallUse) ||
                !TryLocate(end.Wall, lowerPost, out var postUse) || !TryLocate(end.OpeningWall, end.OpeningRim, out var nearUse) ||
                !TryLocate(far.Face, far.FloorStop, out var farFloorUse) || !TryLocate(far.Face, far.WallStop, out var farWallUse) ||
                farFloorUse.Loop != farWallUse.Loop)
                return false;

            var consumesRim = end.ConsumedRimEnd.HasValue;
            var nearFloor = end.ConsumedRimEnd ?? AddVertex(end.Patch.FirstRail.Start);
            if (consumesRim)
            {
                // The entire source rim disappears. Its far vertex and the opposite cut keep
                // their source IDs; the new floor rail ends at that original vertex.
                if (ReadOpposite(end.OpeningRim, at) != nearFloor || GetVertex(nearFloor).Point != end.Patch.FirstRail.Start ||
                    GetEdge(end.OpeningRim).MassAttribute is not null || !TryLocate(end.Floor, end.OpeningRim, out var floorRim) ||
                    floorRim.Loop != floorUse.Loop || !replacements.TryAdd(floorRim, []))
                    return false;
            }
            else if (!TryStation(end.OpeningRim, end.Patch.FirstRail.Start, out var rimStation) ||
                !Clip(end.OpeningRim, at, nearFloor, rimStation))
                return false;

            var farWall = AddVertex(end.Patch.SecondRail.End);
            vertices[oldFar.Index] = new(end.Patch.FirstRail.End) { Tolerance = tolerance };
            if (!Clip(far.FloorStop, oldFar, oldFar, far.FloorStation) ||
                !Clip(far.WallStop, oldFar, farWall, far.WallStation) ||
                !ExtendCap(end.OpeningWall, facet?.OpeningDomain ?? end.OpeningDomain) || !ExtendCap(far.Face, far.Domain))
                return false;

            var surface = facet?.Surface ?? end.Patch.Surface;
            var window = surface.ActiveSurfaceBounds;
            edges[end.Guide.Index] = MakeEdge(surface.CreateIsoCurveAtV(window.V.Min), nearFloor, oldFar);
            var wallRail = AddEdge(surface.CreateIsoCurveAtV(window.V.Max), waypoint, farWall);
            var openingCurve = surface.CreateIsoCurveAtU(window.U.Min);
            var openingArc = consumesRim ? end.OpeningRim : AddEdge(openingCurve, nearFloor, waypoint);
            if (consumesRim)
            {
                edges[openingArc.Index] = MakeEdge(openingCurve, nearFloor, waypoint);
                created.Add(openingArc);
            }
            var farArc = AddEdge(surface.CreateIsoCurveAtU(window.U.Max), oldFar, farWall);
            var floorTrim = Project(end.Floor, end.Guide, !StartsAt(floorUse, at));
            var wallTrim = Project(end.Wall, wallRail, !StartsAt(wallUse, at));
            var joint = Project(end.OpeningWall, openingSeam, reverse: false);
            var near = new BrepTrim(openingArc, null, false, facet?.OpeningParameters ?? end.OpeningParameters);
            var cap = new BrepTrim(farArc, null, false, far.Parameters);
            var oldRim = _loops[nearUse.Loop.Index].GetTrim(nearUse.Slot);
            BrepTrim[] nearForward = consumesRim ? [joint, near with { IsReversed = true }] :
                [joint, near with { IsReversed = true }, oldRim];
            BrepTrim[] nearReverse = consumesRim ? [near, joint with { IsReversed = true }] :
                [oldRim, near, joint with { IsReversed = true }];
            var nearReplacement = StartsAt(nearUse, at) ? nearForward : nearReverse;
            var oldFloorStop = _loops[farFloorUse.Loop.Index].GetTrim(farFloorUse.Slot);
            if (!replacements.TryAdd(floorUse, [floorTrim]) || !replacements.TryAdd(wallUse, [wallTrim]) ||
                retiresLowerPost && !replacements.TryAdd(postUse, []) || !replacements.TryAdd(nearUse, nearReplacement) ||
                !replacements.TryAdd(farFloorUse, StartsAt(farFloorUse, oldFar)
                    ? [cap with { IsReversed = true }, oldFloorStop] : [oldFloorStop, cap]))
                return false;

            var farFloorUv = new Point2d(window.U.Max, window.V.Min);
            var nearWallUv = new Point2d(window.U.Min, window.V.Max);
            var roundLoop = new BrepLoop([LineTrim(end.Guide, false, window.Min, farFloorUv),
                LineTrim(farArc, false, farFloorUv, window.Max), LineTrim(wallRail, true, nearWallUv, window.Max),
                LineTrim(openingArc, true, window.Min, nearWallUv)]);
            arm = new(end, far, floorUse.Loop, wallUse.Loop, nearUse.Loop, farFloorUse.Loop, wallRail, openingArc, farArc, roundLoop, facet);
            return true;
        }

        bool TryLocate(BrepFaceId owner, BrepEdgeId edge, out (BrepLoopId Loop, int Slot) occurrence)
        {
            occurrence = default;
            if (GetRadialEdgeUses(edge).ToArray().Where(use => use.Face == owner).ToArray() is not [var found])
                return false;
            var loop = GetFace(owner).Loops[found.LoopIndex];
            var original = GetLoop(loop).GetTrim(found.TrimIndex);
            if (original.Edge != edge || original.IsReversed != found.IsUpper || original.ParameterCurve is null)
                return false;
            occurrence = (loop, found.TrimIndex);
            return true;
        }

        bool StartsAt((BrepLoopId Loop, int Slot) occurrence, BrepVertexId vertex)
        {
            var trim = _loops[occurrence.Loop.Index].GetTrim(occurrence.Slot);
            return ReadEndpoint(trim.Edge!.Value, trim.IsReversed) == vertex;
        }

        BrepVertexId? ReadOpposite(BrepEdgeId edge, BrepVertexId vertex)
        {
            var original = GetEdge(edge);
            return original.StartVertex == vertex ? original.EndVertex : original.EndVertex == vertex ? original.StartVertex : null;
        }

        bool HasOnlyIncidences(BrepVertexId vertex, BrepEdgeId[] expected)
        {
            if (_shells.Any(shell => shell.Vertex == vertex) || _loops.Any(loop => loop.Vertex == vertex ||
                    Enumerable.Range(0, loop.TrimCount).Any(slot => loop.GetTrim(slot).SingularVertex == vertex)))
                return false;
            return _edges.Select((edge, index) => (edge, id: new BrepEdgeId(index)))
                .Where(item => item.edge.StartVertex == vertex || item.edge.EndVertex == vertex)
                .Select(item => item.id).ToHashSet().SetEquals(expected);
        }

        bool TryStation(BrepEdgeId id, Point3d point, out double parameter)
        {
            parameter = default;
            if (ClosestPointOnEdge(id, point, 0) is not { Distance: var distance, EdgeParameter: { } station } || distance > tolerance / 8)
                return false;
            parameter = station;
            return true;
        }

        bool Clip(BrepEdgeId id, BrepVertexId from, BrepVertexId to, double station)
        {
            var edge = GetEdge(id);
            if (ReadOpposite(id, from) is null || !(edge.Interval.Min < station && station < edge.Interval.Max) ||
                edge.Curve.Evaluate(station).OffsetFrom(vertices[to.Index].Point).Length > tolerance / 8 || !clipped.Add(id))
                return false;
            var retained = edge.StartVertex == from ? edge with { StartVertex = to, Interval = new(station, edge.Interval.Max) } :
                edge with { EndVertex = to, Interval = new(edge.Interval.Min, station) };
            edges[id.Index] = retained.WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return true;
        }

        bool ExtendCap(BrepFaceId id, Bounds2d domain)
        {
            var face = GetFace(id);
            if (face.Plane is not { } plane || face.ModeledDomain is not { } original || !domain.Contains(original.Min) ||
                !domain.Contains(original.Max) || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.ScrewSweepDefinition is not null || face.DraftedSurface is not null ||
                face.NativeScrewProvenance is not null)
                return false;
            if (domain != original)
                faces[id.Index] = new BrepFace(plane, domain, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute)
                    .WithTolerance(face.Tolerance);
            return true;
        }

        bool Closes(List<BrepTrim> boundary)
        {
            for (var i = 0; i < boundary.Count; i++)
            {
                var current = boundary[i];
                var next = boundary[(i + 1) % boundary.Count];
                if (current.Edge is not { } currentEdge || next.Edge is not { } nextEdge ||
                    !EndsAt(currentEdge, current.IsReversed, tail: true, out var tail) ||
                    !EndsAt(nextEdge, next.IsReversed, tail: false, out var head) || tail != head)
                    return false;
            }
            return true;
        }

        bool EndsAt(BrepEdgeId id, bool reversed, bool tail, out BrepVertexId vertex)
        {
            var edge = edges[id.Index];
            var endpoint = tail != reversed ? edge.EndVertex : edge.StartVertex;
            vertex = endpoint.GetValueOrDefault();
            return endpoint.HasValue;
        }

        bool TryRoundOrientation(BrepShell shell, PostFootArmTopology arm, out bool reversed)
        {
            reversed = !Direction(arm.End.Floor, arm.FloorLoop, arm.End.Guide);
            return Direction(arm.End.Wall, arm.WallLoop, arm.WallRail) == reversed &&
                Direction(arm.End.OpeningWall, arm.OpeningLoop, arm.OpeningArc) == reversed &&
                Direction(arm.Far.Face, arm.FarLoop, arm.FarArc) != reversed;

            bool Direction(BrepFaceId owner, BrepLoopId loop, BrepEdgeId id)
            {
                var use = shell.Faces.ToArray().Single(side => side.Face == owner);
                return loops[loop.Index].Edges.ToArray().Single(trim => trim.Edge == id).IsReversed ^ use.IsReversed;
            }
        }

        void AddSectionFace(PostFootArmTopology arm, bool reverse)
        {
            var loop = new BrepLoopId(loops.Count);
            loops.Add(arm.RoundLoop);
            if (arm.Chamfer is { } facet)
            {
                faces.Add(new(facet.Plane, facet.Surface.ActiveSurfaceBounds, [loop], reverse));
                return;
            }
            var patch = arm.End.Patch;
            faces.Add(new(patch.Surface, [loop], reverse, modeledDomain: patch.Surface.ActiveSurfaceBounds,
                surfaceLabel: new CylinderFaceLabel(patch.Cylinder.Frame, patch.Cylinder.Radius)));
        }

        BrepTrim Project(BrepFaceId owner, BrepEdgeId id, bool reverse)
        {
            var original = faces[owner.Index];
            var plane = original.Plane ?? throw new InvalidOperationException("The owner must retain its planar chart.");
            var curve = (BSplineCurve)edges[id.Index].Curve;
            var controls = Array.ConvertAll(curve.ControlPoints.ToArray(), point =>
            {
                var uv = plane.GetParameters(point);
                if (placed && original.ModeledDomain is { } domain && !domain.Contains(uv))
                {
                    // A generated rail at a proven end plane can project a few ulps
                    // past the original UV bound. Keep the chart and certify the lift.
                    var bounded = new Point2d(Math.Clamp(uv.X, domain.Min.X, domain.Max.X),
                        Math.Clamp(uv.Y, domain.Min.Y, domain.Max.Y));
                    var scale = Math.Max(point.MaximumMagnitude, plane.Origin.MaximumMagnitude);
                    var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(64) * scale));
                    if (!FitsProjection(uv.X, bounded.X, plane.AxisU) || !FitsProjection(uv.Y, bounded.Y, plane.AxisV) ||
                        !CurveGapQueries.TryBoundPointDistance(point, plane.Evaluate(bounded.X, bounded.Y), out var gap) || gap > roundoff)
                        throw new ArithmeticException("The generated trim does not meet the original modeled domain.");
                    uv = bounded;

                    bool FitsProjection(double raw, double fitted, Vector3d axis) =>
                        ((RoundedInterval)raw).TightSubtract(fitted).TightMultiply(new RoundedVector3d(axis).Length()).Magnitude <= roundoff;
                }
                return new Point3d(uv.X, uv.Y, 0);
            });
            return new(id, null, reverse, BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
        }

        BrepTrim LineTrim(BrepEdgeId id, bool reverse, Point2d from, Point2d to)
        {
            var clock = edges[id.Index].Interval;
            return new(id, null, reverse, new BSplineCurve2d(1, [from, to], [clock.Min, clock.Min, clock.Max, clock.Max]));
        }

        BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = tolerance });
            return id;
        }

        BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), from, to) { Tolerance = tolerance };

        BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(MakeEdge(curve, from, to));
            created.Add(id);
            return id;
        }

        bool VerifyClocks(Brep made)
        {
            foreach (var id in created.Concat(clipped))
            {
                token.ThrowIfCancellationRequested();
                var retained = clipped.Contains(id);
                var old = retained ? GetEdge(id) : default;
                var edge = made.GetEdge(id);
                var allowance = retained ? Math.Min(tolerance, old.Tolerance > 0 ? old.Tolerance : Tolerance) : tolerance;
                if (!(allowance > 0) || retained && (!ReferenceEquals(edge.Curve, old.Curve) || edge.Tolerance != old.Tolerance) ||
                    made.GetRadialEdgeUses(id) is not [var firstUse, var secondUse] || firstUse.Face == secondUse.Face ||
                    !CheckUse(firstUse) || !CheckUse(secondUse))
                    return false;
                if (!(made.TryBoundEdgeTrimGap(id, allowance, out _, token) || retained &&
                    (id == first.OpeningRim && HoldsRoundedPostFootRimClocks(made, first, at, tolerance, token) ||
                     id == second.OpeningRim && HoldsRoundedPostFootRimClocks(made, second, at, tolerance, token))))
                    return false;

                bool CheckUse(BrepEdgeUseReference use)
                {
                    var face = made.GetFace(use.Face);
                    var trim = made.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    if (trim.Edge != id || trim.ParameterCurve is not { } uv ||
                        !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd) ||
                        BrepCurveGeometry.ReadExactAffineSpline(uv, edge.Interval) is not { } spline)
                        return false;
                    var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                    foreach (var point in spline.ControlPoints)
                        if (!domain.Contains(new Point2d(point.X, point.Y)))
                            return false;
                    if (use.Face.Index < _faces.Length && !ReferenceEquals(face.Plane, GetFace(use.Face).Plane))
                        return false;
                    if (!retained)
                        return true;
                    return TryLocate(use.Face, id, out var prior) && uv is BoundedUvCurve clip &&
                        _loops[prior.Loop.Index].GetTrim(prior.Slot) is var original && trim.IsReversed == original.IsReversed &&
                        ReferenceEquals(clip.Source, original.ParameterCurve is BoundedUvCurve oldClip ? oldClip.Source : original.ParameterCurve);
                }
            }
            return true;
        }
    }
}
