// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two original arms of blend.rs::post_foot_blends_keep_the_mitre_without_a_through_cut.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PostFootMitreArmTopology(PostFootMitreEnd End, BrepLoopId FloorLoop, BrepLoopId WallLoop,
        BrepLoopId FarLoop, BrepEdgeId WallRail, BrepEdgeId Rib, BrepLoop Boundary);

    internal bool TryAssemblePostFootMitre(BrepEdgeRound first, BrepEdgeRound second, BrepBlendRunOutKind kind,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? finished, out BrepFaceId[] added)
    {
        finished = null;
        added = [];
        token.ThrowIfCancellationRequested();
        try
        {
            return TryPreparePostFootMitre(first, second, kind, tolerance, token, out var geometry) &&
                ClearsOriginalPostFootMitre(geometry, tolerance, token) &&
                TryClosePostFootMitre(geometry, tolerance, token, out finished, out added);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryClosePostFootMitre(PostFootMitreGeometry geometry, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? finished, out BrepFaceId[] added)
    {
        finished = null;
        added = [];
        var corner = geometry.Corner;
        if (Opposite(geometry.First.Guide, corner) is not { } farA || Opposite(geometry.Second.Guide, corner) is not { } farB ||
            farA == farB || GetVertex(corner).MassAttribute is not null || GetVertex(farA).MassAttribute is not null ||
            GetVertex(farB).MassAttribute is not null || GetEdge(geometry.First.Guide).MassAttribute is not null ||
            GetEdge(geometry.Second.Guide).MassAttribute is not null)
            return false;

        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var loops = _loops.ToList();
        var faces = _faces.ToList();
        var rebuilt = new Dictionary<(BrepLoopId Loop, int Slot), BrepTrim[]>();
        var clipped = new HashSet<BrepEdgeId>();
        var generated = new HashSet<BrepEdgeId> { geometry.First.Guide, geometry.Second.Guide };
        var joint = AddVertex(geometry.Seam.Evaluate(geometry.Seam.DomainStart));
        vertices[corner.Index] = new(geometry.Seam.Evaluate(geometry.Seam.DomainEnd)) { Tolerance = tolerance };
        var seam = AddEdge(geometry.Seam, joint, corner);
        if (!Clip(geometry.Upright, corner, corner, geometry.UprightStation) ||
            !BuildArm(geometry.First, farA, out var first) || !BuildArm(geometry.Second, farB, out var second))
            return false;

        var relocated = new Dictionary<(BrepLoopId Loop, int Slot), int>();
        for (var i = 0; i < _loops.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var loopId = new BrepLoopId(i);
            var loop = _loops[i];
            var rewritten = new List<BrepTrim>();
            var changed = false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                var replacements = rebuilt.GetValueOrDefault((loopId, j));
                changed |= replacements is not null;
                foreach (var item in replacements ?? [trim])
                {
                    var current = item;
                    if (current.Edge is { } id && !generated.Contains(id) && id == trim.Edge)
                        relocated.Add((loopId, j), rewritten.Count);
                    if (current.Edge is { } clippedId && clipped.Contains(clippedId))
                    {
                        if (current.ParameterCurve is not { } uv)
                            return false;
                        current = current with
                        {
                            ParameterCurve = new BoundedUvCurve(uv is BoundedUvCurve prior ? prior.Source : uv, edges[clippedId.Index].Interval),
                        };
                        changed = true;
                    }
                    rewritten.Add(current);
                }
            }
            if (changed)
                loops[i] = new(rewritten.ToArray());
        }

        var firstId = new BrepFaceId(faces.Count);
        var secondId = new BrepFaceId(faces.Count + 1);
        var shells = _shells.ToArray();
        (bool First, bool Second)? material = null;
        (bool First, bool Second)? exterior = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (!shell.Faces.ToArray().Any(use => use.Face == geometry.Floor))
                continue;
            if (!ReadDirection(shell, first, out var firstReverse) || !ReadDirection(shell, second, out var secondReverse) ||
                firstReverse == secondReverse)
                return false;
            var region = GetRegion(shell.Region);
            if (!region.IsVoid && material is null)
                material = (firstReverse, secondReverse);
            else if (region.IsExterior && exterior is null)
                exterior = (firstReverse, secondReverse);
            else
                return false;
            shells[i] = new(shell.Region, [.. shell.Faces, new(firstId, firstReverse), new(secondId, secondReverse)],
                shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (material is not { } inside || exterior is not { } outside || inside.First == outside.First || inside.Second == outside.Second)
            return false;
        AddFace(first, inside.First);
        AddFace(second, inside.Second);

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < _edges.Length; i++)
        {
            if (generated.Contains(new(i)) || GetAuthoredRadialUses(i) is not { } before)
                continue;
            radial[i] = Array.ConvertAll(before, use => use with
            {
                TrimIndex = relocated[(GetFace(use.Face).Loops[use.LoopIndex], use.TrimIndex)],
            });
        }
        var closed = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in generated.Concat(clipped))
        {
            token.ThrowIfCancellationRequested();
            var edge = closed.GetEdge(id);
            if (closed.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                !HasClock(a) || !HasClock(b) || !closed.TryBoundEdgeTrimGap(id, tolerance, out _, token))
                return false;

            bool HasClock(BrepEdgeUseReference use)
            {
                var face = closed.GetFace(use.Face);
                var trim = closed.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.ParameterCurve is not { } uv ||
                    !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                    return false;
                if (clipped.Contains(id))
                {
                    if (!Locate(use.Face, id, out var old) || uv is not BoundedUvCurve retained)
                        return false;
                    var original = _loops[old.Loop.Index].GetTrim(old.Slot);
                    var clock = original.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : original.ParameterCurve;
                    if (!ReferenceEquals(clock, retained.Source) || trim.IsReversed != original.IsReversed ||
                        !ReferenceEquals(edge.Curve, GetEdge(id).Curve) || edge.Tolerance != GetEdge(id).Tolerance)
                        return false;
                }
                if (BrepCurveGeometry.ReadExactAffineSpline(uv, edge.Interval) is not { } spline)
                    return false;
                var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                foreach (var point in spline.ControlPoints)
                    if (!domain.Contains(new Point2d(point.X, point.Y)))
                        return false;
                return true;
            }
        }
        if (!closed.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !closed.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        finished = closed;
        added = [firstId, secondId];
        return true;

        bool BuildArm(PostFootMitreEnd end, BrepVertexId far, [NotNullWhen(true)] out PostFootMitreArmTopology? arm)
        {
            arm = null;
            if (!Locate(geometry.Floor, end.Guide, out var floorUse) || !Locate(end.Wall, end.Guide, out var wallUse) ||
                !Locate(end.Far.Face, end.Far.FloorStop, out var farFloor) || !Locate(end.Far.Face, end.Far.WallStop, out var farWall) ||
                farFloor.Loop != farWall.Loop)
                return false;
            var window = end.Surface.ActiveSurfaceBounds;
            var floorRail = end.Surface.CreateIsoCurveAtV(window.V.Min);
            var wallRail = end.Surface.CreateIsoCurveAtV(window.V.Max, new(end.WallStart, window.U.Max));
            var capCurve = end.Surface.CreateIsoCurveAtU(window.U.Max);
            vertices[far.Index] = new(floorRail.Evaluate(window.U.Max)) { Tolerance = tolerance };
            var wallEnd = AddVertex(wallRail.Evaluate(window.U.Max));
            if (!Clip(end.Far.FloorStop, far, far, end.Far.FloorStation) ||
                !Clip(end.Far.WallStop, far, wallEnd, end.Far.WallStation))
                return false;
            edges[end.Guide.Index] = MakeEdge(floorRail, joint, far);
            var wallId = AddEdge(wallRail, corner, wallEnd);
            var rib = AddEdge(capCurve, far, wallEnd);
            var capTrim = new BrepTrim(rib, null, false, end.Far.Parameters);
            var oldFloor = _loops[farFloor.Loop.Index].GetTrim(farFloor.Slot);
            if (!rebuilt.TryAdd(floorUse, [Project(geometry.Floor, end.Guide, !StartsAt(floorUse, corner))]) ||
                !rebuilt.TryAdd(wallUse, [Project(end.Wall, wallId, !StartsAt(wallUse, corner))]) ||
                !rebuilt.TryAdd(farFloor, StartsAt(farFloor, far) ? [capTrim with { IsReversed = true }, oldFloor] : [oldFloor, capTrim]))
                return false;

            var capFloorUv = new Point2d(window.U.Max, window.V.Min);
            var topUv = new Point2d(end.WallStart, window.V.Max);
            var boundary = new BrepLoop([UvLine(end.Guide, false, window.Min, capFloorUv),
                UvLine(rib, false, capFloorUv, window.Max), UvLine(wallId, true, topUv, window.Max),
                new BrepTrim(seam, null, true, end.SeamParameters)]);
            arm = new(end, floorUse.Loop, wallUse.Loop, farFloor.Loop, wallId, rib, boundary);
            return true;
        }

        BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(MakeEdge(curve, a, b));
            generated.Add(id);
            return id;
        }

        BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = tolerance });
            return id;
        }

        BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b) { Tolerance = tolerance };

        bool Clip(BrepEdgeId id, BrepVertexId from, BrepVertexId to, double station)
        {
            var old = GetEdge(id);
            if (Opposite(id, from) is null || !(old.Interval.Min < station && station < old.Interval.Max) ||
                !CurveGapQueries.TryBoundPointDistance(old.Curve.Evaluate(station), vertices[to.Index].Point, out var gap) ||
                gap > tolerance / 8 || !clipped.Add(id))
                return false;
            var edge = old.StartVertex == from ? old with { StartVertex = to, Interval = new(station, old.Interval.Max) } :
                old with { EndVertex = to, Interval = new(old.Interval.Min, station) };
            edges[id.Index] = edge.WithNativeCarrier(old.IsNativeBareLine, old.NativeLineBasis);
            return true;
        }

        BrepVertexId? Opposite(BrepEdgeId id, BrepVertexId at)
        {
            var edge = GetEdge(id);
            return edge.StartVertex == at ? edge.EndVertex : edge.EndVertex == at ? edge.StartVertex : null;
        }

        BrepTrim Project(BrepFaceId owner, BrepEdgeId edge, bool reversed)
        {
            var chart = GetFace(owner).Plane ?? throw new InvalidOperationException("Expected the original planar chart.");
            var curve = (BSplineCurve)edges[edge.Index].Curve;
            var controls = Array.ConvertAll(curve.ControlPoints.ToArray(), point =>
            {
                var uv = chart.GetParameters(point);
                return new Point3d(uv.X, uv.Y, 0);
            });
            return new(edge, null, reversed, BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
        }

        BrepTrim UvLine(BrepEdgeId edge, bool reversed, Point2d a, Point2d b)
        {
            var clock = edges[edge.Index].Interval;
            return new(edge, null, reversed, new BSplineCurve2d(1, [a, b], [clock.Min, clock.Min, clock.Max, clock.Max]));
        }

        bool Locate(BrepFaceId owner, BrepEdgeId edge, out (BrepLoopId Loop, int Slot) location)
        {
            location = default;
            if (GetRadialEdgeUses(edge).ToArray().Where(item => item.Face == owner).ToArray() is not [var use])
                return false;
            var loop = GetFace(owner).Loops[use.LoopIndex];
            if (GetLoop(loop).GetTrim(use.TrimIndex) is not { ParameterCurve: not null } trim ||
                trim.Edge != edge || trim.IsReversed != use.IsUpper)
                return false;
            location = (loop, use.TrimIndex);
            return true;
        }

        bool StartsAt((BrepLoopId Loop, int Slot) location, BrepVertexId vertex)
        {
            var trim = _loops[location.Loop.Index].GetTrim(location.Slot);
            return ReadEndpoint(trim.Edge!.Value, trim.IsReversed) == vertex;
        }

        bool ReadDirection(BrepShell shell, PostFootMitreArmTopology arm, out bool reversed)
        {
            reversed = !Direction(geometry.Floor, arm.FloorLoop, arm.End.Guide);
            return Direction(arm.End.Wall, arm.WallLoop, arm.WallRail) == reversed &&
                Direction(arm.End.Far.Face, arm.FarLoop, arm.Rib) != reversed;

            bool Direction(BrepFaceId owner, BrepLoopId loop, BrepEdgeId edge)
            {
                var use = shell.Faces.ToArray().Single(side => side.Face == owner);
                return loops[loop.Index].Edges.ToArray().Single(trim => trim.Edge == edge).IsReversed ^ use.IsReversed;
            }
        }

        void AddFace(PostFootMitreArmTopology arm, bool reversed)
        {
            var loop = new BrepLoopId(loops.Count);
            loops.Add(arm.Boundary);
            var domain = arm.End.Surface.ActiveSurfaceBounds;
            faces.Add(arm.End.Facet is { } facet ? new(facet, domain, [loop], reversed) :
                new(arm.End.Surface, [loop], reversed, modeledDomain: domain, surfaceLabel: arm.End.Cylinder));
        }
    }

    private bool ClearsOriginalPostFootMitre(PostFootMitreGeometry geometry, double tolerance, CancellationToken token)
    {
        var checkedEdges = new HashSet<BrepEdgeId>();
        return ClearsArm(geometry.First, geometry.Second.Wall) && ClearsArm(geometry.Second, geometry.First.Wall);

        bool ClearsArm(PostFootMitreEnd end, BrepFaceId adjoiningWall)
        {
            var sharp = GetVertex(geometry.Corner).Point;
            var guide = GetEdge(end.Guide);
            var far = guide.StartVertex == geometry.Corner ? guide.EndVertex : guide.StartVertex;
            if (far is not { } farId || GetFace(end.Wall).Plane is not { } wall || GetFace(geometry.Floor).Plane is not { } floor)
                return false;
            var cap = GetVertex(farId).Point;
            if (!cap.OffsetFrom(sharp).TryNormalizeDirection(out var along) || !TryReadPostFootCardinal(along, out var u) ||
                !TryReadPostFootCardinal(Normal(end.Wall, wall), out var v) ||
                !TryReadPostFootCardinal(Normal(geometry.Floor, floor), out var h) ||
                !end.Surface.TryGetCertifiedPieceBounds(end.Surface.ActiveSurfaceBounds, out var form))
                return false;

            var mitreFloor = geometry.Seam.Evaluate(geometry.Seam.DomainStart);
            var mitreWall = geometry.Seam.Evaluate(geometry.Seam.DomainEnd);
            var width = new RoundedInterval(v.Read(sharp), v.Read(mitreFloor));
            var height = new RoundedInterval(h.Read(sharp), h.Read(mitreWall));
            var floorRun = new RoundedInterval(u.Read(mitreFloor), u.Read(cap));
            var wallRun = new RoundedInterval(u.Read(sharp), u.Read(cap));
            if (!CheckRectangle(geometry.Floor, u, v, floorRun, width, inside: true,
                    [geometry.First.Guide, geometry.Second.Guide, end.Far.FloorStop]) ||
                !CheckRectangle(end.Wall, u, h, wallRun, height, inside: true,
                    [end.Guide, geometry.Upright, end.Far.WallStop]) ||
                !CheckRectangle(end.Far.Face, v, h, width, height, inside: false,
                    [end.Far.FloorStop, end.Far.WallStop]) ||
                !ReadFaceHull(adjoiningWall, out var adjoining) || adjoining.V.High > width.Low)
                return false;

            var envelope = new PostFootTrimBox(floorRun.Hull(Project(u)), width.Hull(Project(v)), height.Hull(Project(h)));
            for (var i = 0; i < _faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                if (id == geometry.Floor || id == end.Wall || id == adjoiningWall || id == end.Far.Face)
                    continue;
                var zone = Math.Max(Tolerance, GetFace(id).Tolerance);
                var pad = new RoundedInterval(-zone, zone);
                if (!ReadFaceHull(id, out var held) ||
                    !(Disjoint(held.U.TightAdd(pad), envelope.U) || Disjoint(held.V.TightAdd(pad), envelope.V) ||
                      Disjoint(held.H.TightAdd(pad), envelope.H)))
                    return false;
            }
            return true;

            RoundedInterval Project(PostFootCardinal axis) => ((RoundedInterval)axis.Read(form.Min)).Hull(axis.Read(form.Max));
            static bool Disjoint(RoundedInterval a, RoundedInterval b) => a.High < b.Low || a.Low > b.High;
            RoundedInterval Along(PostFootTrimBox box, PostFootCardinal axis) => axis == u ? box.U : axis == v ? box.V : box.H;
            Vector3d Normal(BrepFaceId id, PlanarSurface3d plane) => ReadOutwardFaceUse(id).IsReversed ? plane.Normal.Scale(-1) : plane.Normal;

            bool CheckRectangle(BrepFaceId id, PostFootCardinal x, PostFootCardinal y, RoundedInterval a, RoundedInterval b,
                bool inside, BrepEdgeId[] boundary)
            {
                if (GetFace(id) is not { Plane: { } plane } face || !(a.Low < a.High && b.Low < b.High) ||
                    CertifiedFaceTrims.TryCreate(this, face, cancellationToken: token) is not { } trims)
                    return false;
                var middle = plane.Origin.Along(Unit(x), a.Low / 2 + a.High / 2 - x.Read(plane.Origin))
                    .Along(Unit(y), b.Low / 2 + b.High / 2 - y.Read(plane.Origin));
                if (trims.Classify(new Bounds2d(plane.GetParameters(middle))) != inside)
                    return false;
                var authorized = new HashSet<BrepVertexId>();
                foreach (var edge in boundary)
                {
                    if (GetEdge(edge) is not { StartVertex: { } start, EndVertex: { } finish })
                        return false;
                    authorized.Add(start);
                    authorized.Add(finish);
                }
                foreach (var loop in face.Loops)
                {
                    var trimsInLoop = GetLoop(loop);
                    for (var i = 0; i < trimsInLoop.TrimCount; i++)
                    {
                        token.ThrowIfCancellationRequested();
                        var trim = trimsInLoop.GetTrim(i);
                        if (!ReadTrim(trim, face, out var from, out var to) || trim.Edge is not { } trimId)
                            return false;
                        var box = from.Hull(to);
                        var p = Along(box, x);
                        var q = Along(box, y);
                        if (Disjoint(p, a) || Disjoint(q, b))
                            continue;
                        if (!(p.High <= a.Low || p.Low >= a.High || q.High <= b.Low || q.Low >= b.High))
                            return false;
                        if (!boundary.Contains(trimId) &&
                            !(Authorized(GetEdge(trimId).StartVertex, from, to) || Authorized(GetEdge(trimId).EndVertex, to, from)))
                            return false;
                    }
                }
                return true;

                bool Authorized(BrepVertexId? vertex, PostFootTrimBox from, PostFootTrimBox to) =>
                    vertex is { } found && authorized.Contains(found) &&
                    (Touches(Along(from, x), Along(to, x), a) || Touches(Along(from, y), Along(to, y), b));

                static bool Touches(RoundedInterval at, RoundedInterval away, RoundedInterval side) =>
                    at == (RoundedInterval)side.Low && away.High < side.Low ||
                    at == (RoundedInterval)side.High && away.Low > side.High;
            }

            bool ReadFaceHull(BrepFaceId id, out PostFootTrimBox result)
            {
                result = default;
                var face = GetFace(id);
                PostFootTrimBox? hull = null;
                foreach (var loop in face.Loops)
                {
                    var trims = GetLoop(loop);
                    for (var i = 0; i < trims.TrimCount; i++)
                    {
                        token.ThrowIfCancellationRequested();
                        if (!ReadTrim(trims.GetTrim(i), face, out var a, out var b))
                            return false;
                        hull = hull is { } prior ? prior.Hull(a).Hull(b) : a.Hull(b);
                    }
                }
                if (hull is not { } box)
                    return false;
                result = box;
                return true;
            }

            bool ReadTrim(BrepTrim trim, BrepFace face, out PostFootTrimBox from, out PostFootTrimBox to)
            {
                from = to = default;
                if (face is not { Plane: { } plane, ModeledDomain: { } domain, SurfaceLabel: null,
                        ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
                    trim.Edge is not { } id || trim.ParameterCurve is not { } curve)
                    return false;
                var edge = GetEdge(id);
                if (!edge.Interval.HasSameBounds(curve.DomainStart, curve.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(curve, edge.Interval) is not
                        { Degree: 1, ControlPoints: [var a, var b], Weights.IsEmpty: true } ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                        { Degree: 1, ControlPoints: [var c, var d], Weights.IsEmpty: true })
                    return false;
                if (!checkedEdges.Contains(id))
                {
                    if (GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
                        !HasPostFootClock(first, id, edge.Interval) || !HasPostFootClock(second, id, edge.Interval) ||
                        !TryBoundEdgeTrimGap(id, tolerance, out _, token))
                        return false;
                    checkedEdges.Add(id);
                }
                return Lift(a, c, out from) && Lift(b, d, out to);

                bool Lift(Point3d uv, Point3d xyz, out PostFootTrimBox bound)
                {
                    bound = default;
                    if (uv.Z != 0 || !domain.Contains(new Point2d(uv.X, uv.Y)) ||
                        !TryLiftPostFootComponent(plane, uv, u, out var x) || !TryLiftPostFootComponent(plane, uv, v, out var y) ||
                        !TryLiftPostFootComponent(plane, uv, h, out var z))
                        return false;
                    bound = new(x.Hull(u.Read(xyz)), y.Hull(v.Read(xyz)), z.Hull(h.Read(xyz)));
                    return true;
                }
            }
        }
    }
}
