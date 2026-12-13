// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts separate_ends.rs::square_cap and the cardinal arm checks in separate_ends/corridor.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record PostFootFarCap(BrepFaceId Face, BrepEdgeId FloorStop, double FloorStation,
        BrepEdgeId WallStop, double WallStation, BSplineCurve Parameters, Bounds2d Domain);

    internal sealed record PostFootEndCorridor(PostFootFarCap First, PostFootFarCap Second);
    private readonly record struct PostFootRetainedCap(BrepEdgeId Rib, BrepFaceId Cylinder);

    private readonly record struct PostFootCardinal(int Component, double Sign)
    {
        internal double Read(Point3d p) => Sign * (Component == 0 ? p.X : Component == 1 ? p.Y : p.Z);
        internal double Read(Vector3d v) => Sign * (Component == 0 ? v.X : Component == 1 ? v.Y : v.Z);
    }

    private sealed record PostFootArm(PostFootCardinal U, PostFootCardinal V, PostFootCardinal H,
        PostFootTrimBox Bounds, PostFootTrimBox Occupied, PostFootSeparateEnd End, BrepFaceId OtherWall, PostFootFarCap Far);

    private readonly record struct PostFootTrimBox(RoundedInterval U, RoundedInterval V, RoundedInterval H)
    {
        internal PostFootTrimBox Hull(PostFootTrimBox other) => new(U.Hull(other.U), V.Hull(other.V), H.Hull(other.H));
    }

    // The cardinal certificate keeps every original chart. It does not replace the ordinary end construction.
    internal bool TryCertifyPostFootEndCorridor(PostFootSeparateEnds geometry, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PostFootEndCorridor? corridor) =>
        TryCertifyPostFootEndCorridorWithRetainedCaps(geometry, tolerance, token, null, out corridor);

    private bool TryCertifyPostFootEndCorridorWithRetainedCaps(PostFootSeparateEnds geometry, double tolerance, CancellationToken token,
        IReadOnlyDictionary<BrepFaceId, PostFootRetainedCap>? retainedCaps, [NotNullWhen(true)] out PostFootEndCorridor? corridor)
    {
        corridor = null;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        try
        {
            var at = GetVertex(geometry.Corner).Point;
            if (!TryReadPostFootArm(geometry.First, geometry.Second.Wall, geometry.Corner, at, tolerance, token, out var first) ||
                !TryReadPostFootArm(geometry.Second, geometry.First.Wall, geometry.Corner, at, tolerance, token, out var second) ||
                first.Far.Face == second.Far.Face || first.U != Opposed(second.V) || first.V != Opposed(second.U) || first.H != second.H)
                return false;

            var checkedTrims = new HashSet<BrepEdgeId>();
            if (!ClearsPostFootArm(first, geometry, tolerance, token, checkedTrims, retainedCaps) ||
                !ClearsPostFootArm(second, geometry, tolerance, token, checkedTrims, retainedCaps))
                return false;
            corridor = new(first.Far, second.Far);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static PostFootCardinal Opposed(PostFootCardinal axis) => axis with { Sign = -axis.Sign };
    }

    private bool TryReadPostFootArm(PostFootSeparateEnd end, BrepFaceId otherWall, BrepVertexId corner, Point3d at,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out PostFootArm? arm)
    {
        arm = null;
        var guide = GetEdge(end.Guide);
        var far = guide.StartVertex == corner ? guide.EndVertex : guide.EndVertex == corner ? guide.StartVertex : null;
        var rim = GetEdge(end.OpeningRim);
        var acrossEnd = rim.StartVertex == corner ? rim.EndVertex : rim.EndVertex == corner ? rim.StartVertex : null;
        if (far is not { } vertex || vertex == corner || acrossEnd is not { } acrossVertex || acrossVertex == corner ||
            GetFace(end.Floor).Plane is not { } floorPlane || GetFace(end.Wall).Plane is not { } wallPlane)
            return false;
        var finish = GetVertex(vertex).Point;
        var floorOutward = ReadOutwardFaceUse(end.Floor);
        var wallOutward = ReadOutwardFaceUse(end.Wall);
        var up = floorOutward.IsReversed ? floorPlane.Normal.Scale(-1) : floorPlane.Normal;
        if (!finish.OffsetFrom(at).TryNormalizeDirection(out var along))
            return false;
        if (!TryReadPostFootCardinal(along, out var u) &&
            (!TryReadPostFootRoundedCapStation(end.Guide, corner, vertex, tolerance, token, out finish) ||
             !finish.OffsetFrom(at).TryNormalizeDirection(out along) || !TryReadPostFootCardinal(along, out u)))
            return false;
        var heldAcross = GetVertex(acrossVertex).Point;
        var across = wallOutward.IsReversed ? wallPlane.Normal.Scale(-1) : wallPlane.Normal;
        if (!heldAcross.OffsetFrom(at).TryNormalizeDirection(out var measuredAcross) ||
            measuredAcross != across && !ProvesRoundedPostFootRim(end, corner, at, heldAcross, across, tolerance, token) ||
            !TryReadPostFootCardinal(across, out var v) ||
            !TryReadPostFootCardinal(up, out var h) || u.Component == v.Component || u.Component == h.Component ||
            v.Component == h.Component)
            return false;

        var radius = end.Patch.Cylinder.Radius;
        var startU = u.Read(at);
        var stopU = u.Read(finish);
        var startV = v.Read(at);
        var startH = h.Read(at);
        var firstRail = end.Patch.FirstRail;
        var secondRail = end.Patch.SecondRail;
        if (!(stopU > startU) || u.Read(firstRail.Start) != startU || u.Read(secondRail.Start) != startU ||
            u.Read(firstRail.End) != stopU || u.Read(secondRail.End) != stopU ||
            !LiesOnPostFootLevel(floorPlane, h, startH) || !LiesOnPostFootLevel(wallPlane, v, startV) ||
            !OnRailPlane(firstRail, h, startH) || !OnRailPlane(secondRail, v, startV) ||
            !TryExtendPostFootLimit(startV, radius, out var stopV) || !TryExtendPostFootLimit(startH, radius, out var stopH))
            return false;
        // The original transverse faces certify the axial limits. The outward sums also enclose
        // the calculated rails, whose world coordinates can round away from the original edge.
        stopV = Math.Max(stopV, Math.Max(v.Read(firstRail.Start), v.Read(firstRail.End)));
        stopH = Math.Max(stopH, Math.Max(h.Read(secondRail.Start), h.Read(secondRail.End)));
        if (!double.IsFinite(stopV) || !double.IsFinite(stopH))
            return false;
        var bounds = new PostFootTrimBox(new(startU, stopU), new(startV, stopV), new(startH, stopH));
        var occupied = bounds.Hull(At(firstRail.Start)).Hull(At(firstRail.End))
            .Hull(At(secondRail.Start)).Hull(At(secondRail.End));

        var incident = Enumerable.Range(0, Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            GetEdge(id).StartVertex == vertex || GetEdge(id).EndVertex == vertex).ToArray();
        if (incident.Length != 3 || !FindStop(end.Floor, out var floor, out var a) ||
            !FindStop(end.Wall, out var wall, out var b) || floor == wall || a != b ||
            !TryReadRadialFaceSides(a, end.Floor, out var material, out _, requireMaterial: true))
            return false;

        var cap = GetFace(a);
        var outward = ReadOutwardFaceUse(a);
        var exterior = _regions.SingleOrDefault(region => region.IsExterior);
        if (exterior is null || outward == material)
            return false;
        var hasExteriorSide = false;
        foreach (var shell in exterior.Shells)
            hasExteriorSide |= GetShell(shell).Faces.Contains(outward);
        if (cap.Plane is not { } plane || cap.ModeledDomain is not { } domain || cap.SurfaceLabel is not null ||
            cap.ProceduralBlend is not null || cap.ProceduralSweep is not null || cap.ScrewSweepDefinition is not null ||
            cap.DraftedSurface is not null || cap.NativeScrewProvenance is not null || !hasExteriorSide ||
            (outward.IsReversed ? plane.Normal.Scale(-1) : plane.Normal) != along ||
            !LiesOnPostFootLevel(plane, u, stopU))
            return false;

        if (!ReadContact(floor, end.Patch.FirstRail.End, out var floorStation) ||
            !ReadContact(wall, end.Patch.SecondRail.End, out var wallStation))
            return false;

        var chart = end.Patch.Surface;
        var rib = chart.CreateIsoCurveAtU(chart.ActiveSurfaceBounds.U.Max);
        var controls = new Point3d[rib.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = plane.GetParameters(rib.ControlPoints[i]);
            controls[i] = new(uv.X, uv.Y, 0);
            domain = domain.Include(uv);
        }
        var parameters = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
        if (!rib.TryBoundLiftGap(parameters, plane.CreatePatch(domain), out var gap, resolution: tolerance / 16,
                sufficientBound: tolerance, cancellationToken: token) || gap > tolerance)
            return false;

        arm = new(u, v, h, bounds, occupied, end, otherWall,
            new(a, floor, floorStation, wall, wallStation, parameters, domain));
        return true;

        bool OnRailPlane(LineSegment3d rail, PostFootCardinal normal, double level)
        {
            var allowance = Math.Min(tolerance / 8, CertifiedGeometry.Gamma(64) * Math.Max(Math.Abs(level), radius));
            return ((RoundedInterval)normal.Read(rail.Start)).TightSubtract(level).Magnitude <= allowance &&
                ((RoundedInterval)normal.Read(rail.End)).TightSubtract(level).Magnitude <= allowance;
        }

        PostFootTrimBox At(Point3d point) => new(u.Read(point), v.Read(point), h.Read(point));

        bool FindStop(BrepFaceId owner, out BrepEdgeId id, out BrepFaceId opposite)
        {
            id = default;
            opposite = default;
            if (incident.Where(edge => edge != end.Guide && GetFaceEdgeIds(owner).Contains(edge)).ToArray() is not [var found] ||
                !TryReadPostFootRay(found, vertex, tolerance, token, out _) ||
                GetRadialEdgeUses(found) is not [var first, var second] || (first.Face == owner) == (second.Face == owner))
                return false;
            id = found;
            opposite = first.Face == owner ? second.Face : first.Face;
            return true;
        }

        bool ReadContact(BrepEdgeId id, Point3d contact, out double parameter)
        {
            parameter = default;
            var edge = GetEdge(id);
            if (ClosestPointOnEdge(id, contact, 0) is not { Distance: var distance, EdgeParameter: { } t } ||
                !(distance <= tolerance / 8 && edge.Interval.Min < t && t < edge.Interval.Max))
                return false;
            parameter = t;
            return true;
        }
    }

    private bool TryReadPostFootRoundedCapStation(BrepEdgeId guide, BrepVertexId near, BrepVertexId far, double tolerance,
        CancellationToken token, out Point3d station)
    {
        station = default;
        var edges = new List<BrepEdgeId>(3);
        var supports = new HashSet<BrepFaceId>();
        for (var i = 0; i < _edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex != far && edge.EndVertex != far)
                continue;
            var id = new BrepEdgeId(i);
            if (GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face)
                return false;
            edges.Add(id);
            supports.Add(first.Face);
            supports.Add(second.Face);
        }
        if (edges.Count != 3 || supports.Count != 3 || !edges.Contains(guide))
            return false;

        // The native resolved vertex takes its coordinates from the three
        // exact support planes. This point is used only for the proof station.
        Span<double> levels = stackalloc double[3];
        var axes = 0;
        foreach (var id in supports)
        {
            var owner = GetFace(id);
            if (owner.Plane is not { } plane || !TryReadPostFootCardinal(plane.Normal, out var axis) ||
                !LiesOnPostFootLevel(plane, axis, axis.Read(plane.Origin)) || (axes & 1 << axis.Component) != 0)
                return false;
            levels[axis.Component] = axis.Sign * axis.Read(plane.Origin);
            axes |= 1 << axis.Component;
        }

        var exact = new Point3d(levels[0], levels[1], levels[2]);
        var original = GetVertex(far);
        var scale = Math.Max(exact.MaximumMagnitude, original.Point.MaximumMagnitude);
        var reach = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(64) * scale));
        if (!CurveGapQueries.TryBoundPointDistance(exact, original.Point, out var shift) ||
            !(shift > 0 && shift <= reach && shift <= original.Tolerance))
            return false;

        axes = 0;
        foreach (var id in edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge is not { StartVertex: { } a, EndVertex: { } b } || a == b ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                    { Degree: 1, ControlPoints: [var from, var to], Weights.IsEmpty: true } ||
                edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right) != from ||
                edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left) != to ||
                (a == far ? from : to) != exact || id == guide && (a == far ? b : a) != near ||
                id == guide && (a == far ? to : from) != GetVertex(near).Point ||
                !to.OffsetFrom(from).TryNormalizeDirection(out var direction) || !TryReadPostFootCardinal(direction, out var axis) ||
                (axes & 1 << axis.Component) != 0)
                return false;
            axes |= 1 << axis.Component;
            foreach (var use in GetRadialEdgeUses(id))
            {
                var owner = GetFace(use.Face);
                var trim = GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (owner.Plane is not { } plane || trim.Edge != id || trim.ParameterCurve is not { } uv ||
                    !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(uv, edge.Interval) is not
                        { Degree: 1, ControlPoints: [var p, var q], Weights.IsEmpty: true } ||
                    uv.Evaluate(edge.Interval.Min, SplineKnotSide.Right) != p ||
                    uv.Evaluate(edge.Interval.Max, SplineKnotSide.Left) != q ||
                    !BindsOriginalEndpoint(owner, plane, p, from) || !BindsOriginalEndpoint(owner, plane, q, to))
                    return false;
            }
        }

        station = exact;
        return true;

        static bool BindsOriginalEndpoint(BrepFace owner, PlanarSurface3d plane, Point3d uv, Point3d point)
        {
            var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
            if (uv.Z != 0 || !domain.Contains(new Point2d(uv.X, uv.Y)))
                return false;
            for (var i = 0; i < 3; i++)
            {
                var axis = new PostFootCardinal(i, 1);
                if (!TryLiftPostFootComponent(plane, uv, axis, out var coordinate) || coordinate != (RoundedInterval)axis.Read(point))
                    return false;
            }
            return true;
        }
    }

    private bool ClearsPostFootArm(PostFootArm arm, PostFootSeparateEnds geometry, double tolerance, CancellationToken token,
        HashSet<BrepEdgeId> checkedTrims, IReadOnlyDictionary<BrepFaceId, PostFootRetainedCap>? retainedCaps)
    {
        var nearEdges = new[] { arm.End.OpeningRim, geometry.OpeningCorner };
        var postEdges = geometry.PostCorner;
        var opposite = arm.End.Guide == geometry.First.Guide ? geometry.Second : geometry.First;
        var bounds = arm.Bounds;
        if (!CheckRectangle(arm.End.Floor, arm.H, bounds.H.Low, arm.U, arm.V, inside: true,
                [arm.End.Guide, arm.End.OpeningRim, arm.Far.FloorStop]) ||
            !CheckRectangle(arm.End.Wall, arm.V, bounds.V.Low, arm.U, arm.H, inside: true,
                [arm.End.Guide, arm.Far.WallStop, .. postEdges]) ||
            !CheckRectangle(arm.OtherWall, arm.U, bounds.U.Low, arm.V, arm.H, inside: false,
                [opposite.Guide, .. postEdges]) ||
            !CheckRectangle(arm.End.OpeningWall, arm.U, bounds.U.Low, arm.V, arm.H, inside: false, nearEdges) ||
            !CheckRectangle(arm.Far.Face, arm.U, bounds.U.High, arm.V, arm.H, inside: false,
                [arm.Far.FloorStop, arm.Far.WallStop]))
            return false;

        for (var i = 0; i < Faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (id == arm.End.Floor || id == arm.End.Wall || id == arm.OtherWall || id == arm.End.OpeningWall || id == arm.Far.Face)
                continue;
            var face = GetFace(id);
            if (retainedCaps is not null && retainedCaps.TryGetValue(id, out var cap))
            {
                if (!ClearsPostFootRetainedCap(id, face, cap, arm, tolerance, token))
                    return false;
                continue;
            }
            if (face.Plane is not { } plane)
            {
                var support = new BrepFaceSurface3d(face);
                if (!support.TryGetCertifiedPieceBounds(support.Domain, out var foreignBounds) ||
                    !PostFootForeignSupportSeparates(foreignBounds, Math.Max(face.Tolerance, Tolerance), arm))
                    return false;
                continue;
            }

            PostFootTrimBox? hull = null;
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    if (!TryReadTrimBox(loop.GetTrim(j), face, arm, out var enclosed, out _))
                        return false;
                    hull = hull is { } box ? box.Hull(enclosed) : enclosed;
                }
            }
            if (hull is not { } foreign || MayContact(foreign, plane) &&
                !PostFootPlaneSeparates(plane, arm, Math.Max(tolerance, Math.Max(Tolerance, face.Tolerance))))
                return false;
        }
        return true;

        // Foreign contact at a cap excludes only the two original support sides.
        bool MayContact(PostFootTrimBox box, PlanarSurface3d plane)
        {
            var along = box.U;
            var across = box.V;
            var height = box.H;
            var occupied = arm.Occupied;
            var axial = along.High >= occupied.U.Low && along.Low <= occupied.U.High;
            var axialInterior = along.High > bounds.U.Low && along.Low < bounds.U.High;
            var beside = across.High >= occupied.V.Low && across.Low <= occupied.V.High;
            var above = height.High >= occupied.H.Low && height.Low <= occupied.H.High;
            if (!(axial && beside && above))
                return false;
            if (axialInterior)
                return true;
            // At an axial stop, only exact contact on an original support side is exempt.
            // A foreign trim strictly inside the rounded rail envelope can still interfere.
            return !OnlyTouchesOriginalSide(across, occupied.V, arm.V, bounds.V.Low) &&
                !OnlyTouchesOriginalSide(height, occupied.H, arm.H, bounds.H.Low);

            bool OnlyTouchesOriginalSide(RoundedInterval extent, RoundedInterval envelope, PostFootCardinal axis, double level) =>
                LiesOnPostFootLevel(plane, axis, level) || envelope.Low == level && extent.High == level;
        }

        bool CheckRectangle(BrepFaceId id, PostFootCardinal normal, double level,
            PostFootCardinal x, PostFootCardinal y, bool inside, BrepEdgeId[] allowed)
        {
            var face = GetFace(id);
            if (face.Plane is not { } plane || !LiesOnPostFootLevel(plane, normal, level) ||
                CertifiedFaceTrims.TryCreate(this, face, cancellationToken: token) is not { } trims)
                return false;
            var horizontal = AlongAxis(bounds, x);
            var vertical = AlongAxis(bounds, y);
            var middleX = horizontal.Low / 2 + horizontal.High / 2;
            var middleY = vertical.Low / 2 + vertical.High / 2;
            if (!(horizontal.Low < middleX && middleX < horizontal.High && vertical.Low < middleY && middleY < vertical.High))
                return false;
            var middle = default(Point3d).Along(Unit(normal), level).Along(Unit(x), middleX).Along(Unit(y), middleY);
            if (trims.Classify(new Bounds2d(plane.GetParameters(middle))) != inside)
                return false;

            var authorizedVertices = new HashSet<BrepVertexId>();
            foreach (var edgeId in allowed)
            {
                var edge = GetEdge(edgeId);
                if (edge.StartVertex is { } a)
                    authorizedVertices.Add(a);
                if (edge.EndVertex is { } b)
                    authorizedVertices.Add(b);
            }
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (retainedCaps is not null && retainedCaps.TryGetValue(id, out var cap) && trim.Edge == cap.Rib)
                    {
                        // The two passes can share a far plane. Only the previous circular rib
                        // may use this test, and its whole hull must miss this pass's rectangle.
                        if (!TryReadPostFootRetainedRib(id, face, cap, trim, arm, tolerance, token, out var rimBox))
                            return false;
                        var along = AlongAxis(rimBox, x);
                        var across = AlongAxis(rimBox, y);
                        if (!(along.High < horizontal.Low || along.Low > horizontal.High ||
                              across.High < vertical.Low || across.Low > vertical.High))
                            return false;
                        continue;
                    }
                    if (!TryReadTrimBox(trim, face, arm, out var box, out var endpoints))
                        return false;
                    var a = AlongAxis(box, x);
                    var b = AlongAxis(box, y);
                    if (a.High < horizontal.Low || a.Low > horizontal.High || b.High < vertical.Low || b.Low > vertical.High)
                        continue;
                    if (trim.Edge is not { } idOfTrim)
                        return false;
                    var outsideOpen = a.High <= horizontal.Low || inside && a.Low >= horizontal.High || b.High <= vertical.Low;
                    if (outsideOpen && (allowed.Contains(idOfTrim) || HasAuthorizedEndpoint(idOfTrim, endpoints)))
                        continue;
                    var q = (X: AlongAxis(endpoints.Start, x), Y: AlongAxis(endpoints.Start, y));
                    var r = (X: AlongAxis(endpoints.End, x), Y: AlongAxis(endpoints.End, y));
                    if (PostFootTrimSeparates(q, r, horizontal, vertical))
                        continue;
                    var roundoff = PostFootArithmeticReach(tolerance, horizontal.Magnitude, vertical.Magnitude, Math.Abs(level));
                    if (!allowed.Contains(idOfTrim) ||
                        !(a.High <= ((RoundedInterval)horizontal.Low).TightAdd(roundoff).Low &&
                            ProvesPostFootTrimLevel(idOfTrim, id, plane, trim, x, horizontal.Low) ||
                            inside && a.Low >= ((RoundedInterval)horizontal.High).TightSubtract(roundoff).High &&
                            ProvesPostFootTrimLevel(idOfTrim, id, plane, trim, x, horizontal.High) ||
                            b.High <= ((RoundedInterval)vertical.Low).TightAdd(roundoff).Low &&
                            ProvesPostFootTrimLevel(idOfTrim, id, plane, trim, y, vertical.Low)) ||
                        !TryBoundEdgeTrimGap(idOfTrim, roundoff, out _, token))
                        return false;
                }
            }
            return true;

            bool HasAuthorizedEndpoint(BrepEdgeId idOfTrim, (PostFootTrimBox Start, PostFootTrimBox End) endpoints)
            {
                // Only a single endpoint can use an attachment of another trim.
                var edge = GetEdge(idOfTrim);
                return IsAllowed(edge.StartVertex, endpoints.Start, endpoints.End) ||
                    IsAllowed(edge.EndVertex, endpoints.End, endpoints.Start);

                bool IsAllowed(BrepVertexId? id, PostFootTrimBox on, PostFootTrimBox away)
                {
                    if (id is not { } vertex || !authorizedVertices.Contains(vertex))
                        return false;
                    var first = AlongAxis(on, x);
                    var second = AlongAxis(on, y);
                    var awayFirst = AlongAxis(away, x);
                    var awaySecond = AlongAxis(away, y);
                    return first == (RoundedInterval)horizontal.Low && awayFirst.High < horizontal.Low ||
                        inside && first == (RoundedInterval)horizontal.High && awayFirst.Low > horizontal.High ||
                        second == (RoundedInterval)vertical.Low && awaySecond.High < vertical.Low;
                }
            }
        }

        bool TryReadTrimBox(BrepTrim trim, BrepFace face, PostFootArm item, out PostFootTrimBox box,
            out (PostFootTrimBox Start, PostFootTrimBox End) endpoints)
        {
            box = default;
            endpoints = default;
            if (face.Plane is not { } plane || trim.Edge is not { } id || trim.ParameterCurve is not { } parameters)
                return false;
            var edge = GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(parameters, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } uv ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } carrier)
                return false;
            if (!checkedTrims.Contains(id))
            {
                var radials = GetRadialEdgeUses(id);
                if (radials is not [var a, var b] || a.Face == b.Face || !HasAuthoredTrim(a) || !HasAuthoredTrim(b) ||
                    !TryBoundEdgeTrimGap(id, tolerance, out _, token))
                    return false;
                checkedTrims.Add(id);
            }

            for (var i = 0; i < 2; i++)
            {
                var point = uv.ControlPoints[i];
                if (!TryLiftPostFootComponent(plane, point, item.U, out var first) ||
                    !TryLiftPostFootComponent(plane, point, item.V, out var second) ||
                    !TryLiftPostFootComponent(plane, point, item.H, out var third))
                    return false;
                var spatial = carrier.ControlPoints[i];
                var lifted = new PostFootTrimBox(first, second, third);
                var fromCarrier = new PostFootTrimBox(item.U.Read(spatial), item.V.Read(spatial), item.H.Read(spatial));
                var end = lifted.Hull(fromCarrier);
                if (i == 0)
                    endpoints.Start = end;
                else
                    endpoints.End = end;
            }
            box = endpoints.Start.Hull(endpoints.End);
            return true;

            bool HasAuthoredTrim(BrepEdgeUseReference use) =>
                GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex) is { Edge: { } edgeId, ParameterCurve: not null } && edgeId == id;
        }

        RoundedInterval AlongAxis(PostFootTrimBox box, PostFootCardinal axis) =>
            axis == arm.U ? box.U : axis == arm.V ? box.V : box.H;
    }

    private bool ClearsPostFootRetainedCap(BrepFaceId id, BrepFace face, PostFootRetainedCap cap, PostFootArm arm,
        double tolerance, CancellationToken token)
    {
        if (face.Plane is null || face.Loops.Length != 1 ||
            GetFace(cap.Cylinder).SurfaceLabel is not CylinderFaceLabel)
            return false;

        // A first-pass circular end can make an original remote plane non-affine in its trim.
        // Enclose the entire original chart and its actual paired edges before excluding the face.
        var support = new BrepFaceSurface3d(face);
        if (!support.TryGetCertifiedPieceBounds(support.Domain, out var bounds))
            return false;
        var loop = GetLoop(face.Loops[0]);
        var covered = false;
        var zone = Math.Max(face.Tolerance, Tolerance);
        for (var slot = 0; slot < loop.TrimCount; slot++)
        {
            token.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(slot);
            if (trim.Edge is not { } edgeId || trim.ParameterCurve is not { } curve)
                return false;
            var edge = GetEdge(edgeId);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !edge.Interval.HasSameBounds(curve.DomainStart, curve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(curve, edge.Interval) is not { } uv ||
                GetRadialEdgeUses(edgeId) is not [var first, var second] || first.Face == second.Face ||
                !HasPostFootClock(first, edgeId, edge.Interval) || !HasPostFootClock(second, edgeId, edge.Interval) ||
                !TryBoundEdgeTrimGap(edgeId, tolerance, out _, token))
                return false;
            if (edgeId == cap.Rib)
            {
                if (covered || uv is not { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 } ||
                    first.Face != id && second.Face != id || first.Face != cap.Cylinder && second.Face != cap.Cylinder)
                    return false;
                covered = true;
            }
            else if (uv is not { Degree: 1, ControlPoints.Length: 2 })
                return false;
            foreach (var point in uv.ControlPoints)
                if (point.Z != 0 || !support.Domain.Contains(new Point2d(point.X, point.Y)))
                    return false;
            zone = Math.Max(zone, Math.Max(edge.Tolerance, Math.Max(GetVertex(start).Tolerance, GetVertex(end).Tolerance)));
        }
        var allowance = Math.BitIncrement(zone + tolerance);
        return covered && double.IsFinite(allowance) && PostFootForeignSupportSeparates(bounds, allowance, arm);
    }

    private bool TryReadPostFootRetainedRib(BrepFaceId id, BrepFace face, PostFootRetainedCap cap, BrepTrim trim,
        PostFootArm arm, double tolerance, CancellationToken token, out PostFootTrimBox box)
    {
        box = default;
        var edge = GetEdge(cap.Rib);
        var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
        if (face.Plane is not { } plane || trim.Edge != cap.Rib || trim.ParameterCurve is not { } parameters ||
            !edge.Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd) ||
            edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            GetFace(cap.Cylinder).SurfaceLabel is not CylinderFaceLabel ||
            GetRadialEdgeUses(cap.Rib) is not [var first, var second] || first.Face == second.Face ||
            first.Face != id && second.Face != id || first.Face != cap.Cylinder && second.Face != cap.Cylinder ||
            !HasPostFootClock(first, cap.Rib, edge.Interval) || !HasPostFootClock(second, cap.Rib, edge.Interval) ||
            BrepCurveGeometry.ReadExactAffineSpline(parameters, edge.Interval) is not
                { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 } uv ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 } spatial ||
            !TryBoundEdgeTrimGap(cap.Rib, tolerance, out _, token))
            return false;

        var zone = Math.Max(Math.Max(face.Tolerance, Tolerance),
            Math.Max(edge.Tolerance, Math.Max(GetVertex(start).Tolerance, GetVertex(end).Tolerance)));
        var allowance = Math.BitIncrement(zone + tolerance);
        if (!double.IsFinite(allowance))
            return false;
        var pad = new RoundedInterval(-allowance, allowance);
        for (var i = 0; i < uv.ControlPoints.Length; i++)
        {
            var p = uv.ControlPoints[i];
            if (p.Z != 0 || !domain.Contains(new Point2d(p.X, p.Y)) ||
                !TryLiftPostFootComponent(plane, p, arm.U, out var u) ||
                !TryLiftPostFootComponent(plane, p, arm.V, out var v) ||
                !TryLiftPostFootComponent(plane, p, arm.H, out var h))
                return false;
            var q = spatial.ControlPoints[i];
            var hull = new PostFootTrimBox(u.Hull(arm.U.Read(q)).TightAdd(pad), v.Hull(arm.V.Read(q)).TightAdd(pad),
                h.Hull(arm.H.Read(q)).TightAdd(pad));
            box = i == 0 ? hull : box.Hull(hull);
        }
        return box.U.IsFinite && box.V.IsFinite && box.H.IsFinite;
    }

    private bool HasPostFootClock(BrepEdgeUseReference use, BrepEdgeId edgeId, ParameterInterval interval)
    {
        var authored = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        return authored.Edge == edgeId && authored.IsReversed == use.IsUpper && authored.ParameterCurve is { } uv &&
            interval.HasSameBounds(uv.DomainStart, uv.DomainEnd);
    }

    private static bool PostFootForeignSupportSeparates(Bounds3d bounds, double zone, PostFootArm arm) =>
        PostFootForeignSupportSeparates(bounds, zone, arm.U, arm.Occupied.U) ||
        PostFootForeignSupportSeparates(bounds, zone, arm.V, arm.Occupied.V) ||
        PostFootForeignSupportSeparates(bounds, zone, arm.H, arm.Occupied.H);

    private static bool PostFootForeignSupportSeparates(Bounds3d bounds, double zone, PostFootCardinal axis, RoundedInterval limit)
    {
        var range = ((RoundedInterval)axis.Read(bounds.Min)).Hull(axis.Read(bounds.Max));
        var padded = range.TightAdd(new(-zone, zone));
        return padded.High < limit.Low || padded.Low > limit.High;
    }

    private static bool TryReadPostFootCardinal(Vector3d direction, out PostFootCardinal axis)
    {
        axis = default;
        if (direction is { X: 1 or -1, Y: 0, Z: 0 })
            axis = new(0, direction.X);
        else if (direction is { X: 0, Y: 1 or -1, Z: 0 })
            axis = new(1, direction.Y);
        else if (direction is { X: 0, Y: 0, Z: 1 or -1 })
            axis = new(2, direction.Z);
        return axis.Sign != 0;
    }

    private static Vector3d Unit(PostFootCardinal axis) => axis.Component switch
    {
        0 => new(axis.Sign, 0, 0),
        1 => new(0, axis.Sign, 0),
        _ => new(0, 0, axis.Sign),
    };

    private static bool LiesOnPostFootLevel(PlanarSurface3d plane, PostFootCardinal axis, double station) =>
        axis.Read(plane.AxisU) == 0 && axis.Read(plane.AxisV) == 0 && axis.Read(plane.Origin) == station;

    private static bool TryExtendPostFootLimit(double origin, double size, out double outside)
    {
        var (sum, residual) = FloatingPointExpansion.AddWithResidual(origin, size);
        outside = residual > 0 ? Math.BitIncrement(sum) : sum;
        return double.IsFinite(outside) && double.IsFinite(residual) && origin < outside;
    }

    private static bool TryLiftPostFootComponent(PlanarSurface3d plane, Point3d uv, PostFootCardinal axis,
        out RoundedInterval bounds)
    {
        bounds = default;
        if (!FloatingPointExpansion.TryProduct(axis.Read(plane.AxisU), uv.X, out var u) ||
            !FloatingPointExpansion.TryProduct(axis.Read(plane.AxisV), uv.Y, out var v))
            return false;
        var exact = FloatingPointExpansion.Add([axis.Read(plane.Origin)], FloatingPointExpansion.Add(u, v));
        foreach (var value in exact)
            bounds = bounds.TightAdd(value);
        return bounds.IsFinite;
    }
}
