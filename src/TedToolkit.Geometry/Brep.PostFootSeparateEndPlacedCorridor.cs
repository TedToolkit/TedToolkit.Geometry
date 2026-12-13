// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts separate_ends/corridor/placed.rs and its shared original support levels.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PlacedPostFootAxis(Vector3d Direction, RoundedInterval SquaredLength)
    {
        internal static PlacedPostFootAxis Create(Vector3d direction)
        {
            var vector = new RoundedVector3d(direction);
            return new(direction, vector.Dot(vector));
        }

        internal RoundedInterval Read(Point3d point, Point3d anchor)
        {
            var direction = new RoundedVector3d(Direction);
            return (new RoundedVector3d(point) - new RoundedVector3d(anchor)).Dot(direction) / SquaredLength;
        }

        internal RoundedInterval Read(Bounds3d bounds, Point3d anchor)
        {
            var box = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y), new(bounds.Min.Z, bounds.Max.Z));
            return (box - new RoundedVector3d(anchor)).Dot(new RoundedVector3d(Direction)) / SquaredLength;
        }

        internal int ChartSign(Vector3d direction) => direction == Direction ? 1 : direction == Direction.Scale(-1) ? -1 : 0;
    }

    private readonly record struct PlacedPostFootChartAxis(RoundedInterval Origin, int U, int V)
    {
        internal bool IsNormal => U == 0 && V == 0;

        internal RoundedInterval Read(Point3d uv) => Origin.TightAdd(U * uv.X).TightAdd(V * uv.Y);

        internal double TransverseParameter(Point3d uv) => U != 0 ? uv.X : uv.Y;
    }

    private readonly record struct PlacedPostFootChart(PlanarSurface3d Plane, PlacedPostFootChartAxis U,
        PlacedPostFootChartAxis V, PlacedPostFootChartAxis H)
    {
        internal PlacedPostFootChartAxis Along(int axis) => axis == 0 ? U : axis == 1 ? V : H;
    }

    private readonly record struct PlacedPostFootBoundary(BrepFaceId Face, int Axis, double Level);

    private sealed record PlacedPostFootArm(PlacedPostFootAxis U, PlacedPostFootAxis V, PlacedPostFootAxis H,
        Point3d Anchor, PostFootSeparateEnd End, PostFootSeparateEnd Opposite, PostFootFarCap Far,
        PostFootTrimBox Limits, PostFootTrimBox Occupied, double Roundoff);

    internal bool TryCertifyPostFootPlacedEndCorridor(PostFootSeparateEnds geometry, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PostFootEndCorridor? corridor)
    {
        corridor = null;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || geometry.First.Floor != geometry.Second.Floor ||
            GetFace(geometry.First.Floor).Plane is not { } floor || floor.AxisU.Z != 0 ||
            floor.AxisV != new Vector3d(-floor.AxisU.Y, floor.AxisU.X, 0) ||
            floor.AxisU.X == 0 || floor.AxisU.Y == 0 ||
            (ReadOutwardFaceUse(geometry.First.Floor).IsReversed ? floor.Normal.Scale(-1) : floor.Normal) != new Vector3d(0, 0, 1))
            return false;

        try
        {
            var anchor = GetVertex(geometry.Corner).Point;
            if (!TryReadPlacedPostFootArm(geometry.First, geometry.Second, geometry.Corner, anchor, floor, tolerance, token, out var first) ||
                !TryReadPlacedPostFootArm(geometry.Second, geometry.First, geometry.Corner, anchor, floor, tolerance, token, out var second) ||
                first.Far.Face == second.Far.Face || first.U.Direction != second.V.Direction.Scale(-1) ||
                first.V.Direction != second.U.Direction.Scale(-1))
                return false;
            var bores = new Dictionary<BrepFaceId, PlacedPostFootBore>();
            var detachedFaces = new HashSet<BrepFaceId>();
            var certified = new HashSet<BrepEdgeId>();
            for (var index = 0; index < Faces.Length; index++)
            {
                token.ThrowIfCancellationRequested();
                if (Faces[index].Plane is not null)
                    continue;
                var id = new BrepFaceId(index);
                if (ClearsPlacedPostFootPlainPatch(id, first, second, tolerance, token, certified))
                {
                    detachedFaces.Add(id);
                    continue;
                }
                if (!TryBoundPlacedPostFootBore(id, tolerance, token, out var bore))
                    return false;
                bores.Add(id, bore);
            }
            if (!ClearsPlacedPostFootArm(first, geometry, tolerance, token, certified, bores, detachedFaces) ||
                !ClearsPlacedPostFootArm(second, geometry, tolerance, token, certified, bores, detachedFaces))
                return false;
            corridor = new(first.Far, second.Far);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool ClearsPlacedPostFootPlainPatch(BrepFaceId id, PlacedPostFootArm first, PlacedPostFootArm second, double tolerance,
        CancellationToken token, HashSet<BrepEdgeId> certified)
    {
        var face = GetFace(id);
        if (face is not { Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
            OffsetDefinition: null, ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
            face.Loops is not [var loopId] || face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } patch ||
            !patch.Weights.IsEmpty || !AffineSurfaceChart.TryCreate(patch, out _) || GetLoop(loopId) is not { Vertex: null } boundary ||
            boundary.TrimCount < 3 || boundary.Edges.Length != boundary.TrimCount)
            return false;

        var active = patch.ActiveSurfaceBounds;
        var modeled = face.ModeledDomain ?? active;
        if (!modeled.IsBounded || !active.Contains(modeled.Min) || !active.Contains(modeled.Max))
            return false;
        var points = patch.ControlPoints;
        var scale = Math.Max(1, Math.Max(Math.Max(points[0].MaximumMagnitude, points[1].MaximumMagnitude),
            Math.Max(points[2].MaximumMagnitude, points[3].MaximumMagnitude)));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(64) * scale));
        var baseU = new RoundedVector3d(points[2]) - new RoundedVector3d(points[0]);
        var baseV = new RoundedVector3d(points[1]) - new RoundedVector3d(points[0]);
        var cross = new RoundedVector3d(points[3]) - new RoundedVector3d(points[1]) - baseU;
        if (!(cross.ScaledLength().High <= roundoff) ||
            !(baseU.Cross(baseV).ScaledLength().Low > ((RoundedInterval)roundoff).TightMultiply(baseU.ScaledLength().TightAdd(baseV.ScaledLength())).High))
            return false;

        var zone = Math.Max(Tolerance, face.Tolerance);
        var edges = new HashSet<BrepEdgeId>();
        for (var slot = 0; slot < boundary.TrimCount; slot++)
        {
            token.ThrowIfCancellationRequested();
            if (boundary.GetTrim(slot) is not { Edge: { } edgeId } || !edges.Add(edgeId))
                return false;
            var edge = GetEdge(edgeId);
            if (edge is not { StartVertex: { } a, EndVertex: { } b } || a == b ||
                GetRadialEdgeUses(edgeId) is not [var left, var right] || left.Face == right.Face ||
                !(IsOriginalOccurrence(left, slot) || IsOriginalOccurrence(right, slot)) ||
                !ReadsAuthoredClock(left, edgeId, edge.Interval) || !ReadsAuthoredClock(right, edgeId, edge.Interval))
                return false;
            zone = Math.Max(zone, Math.Max(edge.Tolerance, Math.Max(GetVertex(a).Tolerance, GetVertex(b).Tolerance)));
            if (!certified.Contains(edgeId))
            {
                if (!TryBoundEdgeTrimGap(edgeId, tolerance, out _, token))
                    return false;
                certified.Add(edgeId);
            }
        }

        // Positive linear blending encloses the whole active patch, even
        // where the stored affine net differs from exact planarity by roundoff.
        var margin = ((RoundedInterval)zone).TightMultiply(2).High;
        return Clears(first, points, margin) && Clears(second, points, margin);

        bool IsOriginalOccurrence(BrepEdgeUseReference use, int slot) => use.Face == id && use.LoopIndex == 0 && use.TrimIndex == slot;

        bool ReadsAuthoredClock(BrepEdgeUseReference use, BrepEdgeId edge, ParameterInterval range)
        {
            var owner = GetFace(use.Face);
            var trim = GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
            if (trim.Edge != edge || trim.ParameterCurve is not { } curve ||
                !range.HasSameBounds(curve.DomainStart, curve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(curve, range) is not { Degree: 1, ControlPoints.Length: 2 } uv)
                return false;
            foreach (var point in uv.ControlPoints)
                if (point.Z != 0 || !domain.Contains(new Point2d(point.X, point.Y)))
                    return false;
            return true;
        }

        static bool Clears(PlacedPostFootArm arm, ReadOnlySpan<Point3d> controls, double margin)
        {
            var hull = At(controls[0]);
            foreach (var point in controls[1..])
                hull = hull.Hull(At(point));
            return Separate(hull.U, arm.Occupied.U) || Separate(hull.V, arm.Occupied.V) || Separate(hull.H, arm.Occupied.H);

            PostFootTrimBox At(Point3d point) => new(arm.U.Read(point, arm.Anchor), arm.V.Read(point, arm.Anchor), arm.H.Read(point, arm.Anchor));

            bool Separate(RoundedInterval hull, RoundedInterval occupied) =>
                hull.TightAdd(margin).High < occupied.Low || hull.TightSubtract(margin).Low > occupied.High;
        }
    }

    private bool TryReadPlacedPostFootArm(PostFootSeparateEnd end, PostFootSeparateEnd opposite, BrepVertexId corner,
        Point3d anchor, PlanarSurface3d floor, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PlacedPostFootArm? arm)
    {
        arm = null;
        if (!TryReadPostFootRay(end.Guide, corner, tolerance, token, out var guide) ||
            !TryReadPostFootRay(end.OpeningRim, corner, tolerance, token, out var rim) ||
            !ReadDirection(guide.Direction, out var u) || !ReadDirection(rim.Direction, out var v) ||
            u.ChartSign(v.Direction) != 0 || GetFace(end.Wall).Plane is not { } wall ||
            Outward(end.Wall, wall).Dot(v.Direction) <= 0)
            return false;
        var h = PlacedPostFootAxis.Create(new(0, 0, 1));
        var radius = end.Patch.Cylinder.Radius;
        var finish = GetVertex(guide.End).Point;
        var scale = Math.Max(radius, Math.Max(anchor.MaximumMagnitude, finish.MaximumMagnitude));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(64) * scale));
        if (!(roundoff > 0) || !Near(u.Read(GetVertex(rim.End).Point, anchor), 0) || !Near(v.Read(finish, anchor), 0) ||
            !Near(h.Read(finish, anchor), 0) || !Near(h.Read(GetVertex(rim.End).Point, anchor), 0))
            return false;

        var incident = Enumerable.Range(0, Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = GetEdge(id);
            return edge.StartVertex == guide.End || edge.EndVertex == guide.End;
        }).ToArray();
        if (incident.Length != 3 || !FindStop(end.Floor, out var floorStop, out var capId) ||
            !FindStop(end.Wall, out var wallStop, out var peer) || floorStop == wallStop || capId != peer ||
            !TryReadRadialFaceSides(capId, end.Floor, out var material, out _, requireMaterial: true))
            return false;
        var cap = GetFace(capId);
        var capSide = ReadOutwardFaceUse(capId);
        var exterior = _regions.SingleOrDefault(region => region.IsExterior);
        if (cap.Plane is not { } plane || cap.ModeledDomain is not { } domain || cap.SurfaceLabel is not null ||
            cap.ProceduralBlend is not null || cap.ProceduralSweep is not null || cap.NativeScrewProvenance is not null ||
            cap.ScrewSweepDefinition is not null || cap.DraftedSurface is not null || cap.OffsetDefinition is not null ||
            exterior is null || material == capSide || !exterior.Shells.ToArray().Any(shell => GetShell(shell).Faces.Contains(capSide)) ||
            Outward(capId, plane).Dot(u.Direction) <= 0 ||
            !ReadContact(floorStop, end.Patch.FirstRail.End, out var floorStation) ||
            !ReadContact(wallStop, end.Patch.SecondRail.End, out var wallStation))
            return false;

        var axial = u.Read(plane.Origin, anchor);
        var length = axial.Low / 2 + axial.High / 2;
        var width = ((RoundedInterval)radius / RoundedInterval.Outward(Math.Sqrt(u.SquaredLength.Low), Math.Sqrt(u.SquaredLength.High))).High;
        var firstRail = end.Patch.FirstRail;
        var secondRail = end.Patch.SecondRail;
        var startA = At(firstRail.Start);
        var startB = At(secondRail.Start);
        var stopA = At(firstRail.End);
        var stopB = At(secondRail.End);
        if (!(length > tolerance && width > tolerance && double.IsFinite(width)) || !Near(axial, length) ||
            !Near(u.Read(finish, anchor), length) || !Near(startA.U, 0) || !Near(startB.U, 0) ||
            !Near(stopA.U, length) || !Near(stopB.U, length) || !Near(startA.H, 0) || !Near(stopA.H, 0) ||
            !Near(startB.V, 0) || !Near(stopB.V, 0))
            return false;
        var vEnd = Math.Max(width, Math.Max(startA.V.High, stopA.V.High));
        var hEnd = Math.Max(radius, Math.Max(startB.H.High, stopB.H.High));
        var limits = new PostFootTrimBox(new(0, length), new(0, vEnd), new(0, hEnd));

        var chart = end.Patch.Surface;
        var rib = chart.CreateIsoCurveAtU(chart.ActiveSurfaceBounds.U.Max);
        var controls = new Point3d[rib.ControlPoints.Length];
        var occupied = limits.Hull(startA).Hull(startB).Hull(stopA).Hull(stopB);
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = plane.GetParameters(rib.ControlPoints[i]);
            controls[i] = new(uv.X, uv.Y, 0);
            domain = domain.Include(uv);
        }
        foreach (var control in chart.ControlPoints)
            occupied = occupied.Hull(At(control));
        var parameters = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
        if (!rib.TryBoundLiftGap(parameters, plane.CreatePatch(domain), out var gap, resolution: tolerance / 16,
                sufficientBound: tolerance, cancellationToken: token) || gap > tolerance)
            return false;
        arm = new(u, v, h, anchor, end, opposite, new(capId, floorStop, floorStation, wallStop, wallStation, parameters, domain),
            limits, occupied, roundoff);
        return true;

        Vector3d Outward(BrepFaceId face, PlanarSurface3d plane) =>
            ReadOutwardFaceUse(face).IsReversed ? plane.Normal.Scale(-1) : plane.Normal;

        bool Near(RoundedInterval bounds, double value) => bounds.TightSubtract(value).Magnitude <= roundoff;

        PostFootTrimBox At(Point3d point) => new(u.Read(point, anchor), v.Read(point, anchor), h.Read(point, anchor));

        bool ReadDirection(Vector3d direction, out PlacedPostFootAxis axis)
        {
            axis = default;
            var a = direction.Dot(floor.AxisU);
            var b = direction.Dot(floor.AxisV);
            if (!(Math.Min(Math.Abs(a), Math.Abs(b)) <= CertifiedGeometry.Gamma(64)) ||
                !(Math.Max(Math.Abs(a), Math.Abs(b)) > .5))
                return false;
            axis = PlacedPostFootAxis.Create(Math.Abs(a) > Math.Abs(b) ? floor.AxisU.Scale(Math.CopySign(1, a)) :
                floor.AxisV.Scale(Math.CopySign(1, b)));
            return axis.SquaredLength.Low > 0;
        }

        bool FindStop(BrepFaceId owner, out BrepEdgeId id, out BrepFaceId other)
        {
            id = default;
            other = default;
            if (incident.Where(edge => edge != end.Guide && GetFaceEdgeIds(owner).Contains(edge)).ToArray() is not [var found] ||
                !TryReadPostFootRay(found, guide.End, tolerance, token, out _) ||
                GetRadialEdgeUses(found) is not [var a, var b] || (a.Face == owner) == (b.Face == owner))
                return false;
            id = found;
            other = a.Face == owner ? b.Face : a.Face;
            return true;
        }

        bool ReadContact(BrepEdgeId id, Point3d point, out double station)
        {
            station = default;
            var active = GetEdge(id).Interval;
            if (ClosestPointOnEdge(id, point, 0) is not { Distance: var distance, EdgeParameter: { } parameter } ||
                distance > roundoff || !(active.Min < parameter && parameter < active.Max))
                return false;
            station = parameter;
            return true;
        }
    }

    private bool ClearsPlacedPostFootArm(PlacedPostFootArm arm, PostFootSeparateEnds geometry, double tolerance,
        CancellationToken token, HashSet<BrepEdgeId> certified, Dictionary<BrepFaceId, PlacedPostFootBore> bores,
        HashSet<BrepFaceId> detachedFaces)
    {
        var end = arm.End;
        var limits = arm.Limits;
        var rimBounds = new Dictionary<(BrepFaceId Face, BrepEdgeId Edge), PostFootTrimBox>();
        foreach (var (id, bore) in bores)
        {
            token.ThrowIfCancellationRequested();
            var bounds = ProjectBox(bore.Bounds);
            var margin = ForeignMargin(GetFace(id));
            if (!Separate(bounds.U, arm.Occupied.U, margin) && !Separate(bounds.V, arm.Occupied.V, margin) &&
                !Separate(bounds.H, arm.Occupied.H, margin))
                return false;
            rimBounds.Add((bore.First.Owner, bore.First.Edge), ProjectBox(bore.First.Bounds));
            rimBounds.Add((bore.Second.Owner, bore.Second.Edge), ProjectBox(bore.Second.Bounds));
        }
        var boundary = new PlacedPostFootBoundary[]
        {
            new(end.Floor, 2, 0), new(end.Wall, 1, 0), new(arm.Opposite.Wall, 0, 0),
            new(end.OpeningWall, 0, 0), new(arm.Far.Face, 0, limits.U.High),
        };
        // The other opening wall is foreign to this arm. It shares the wall's transverse
        // level only through their original incident corner and their entire affine charts.
        var oppositeOpening = new PlacedPostFootBoundary(arm.Opposite.OpeningWall, 1, 0);
        PlacedPostFootBoundary[] contacts = [.. boundary, oppositeOpening];
        var charts = new Dictionary<BrepFaceId, PlacedPostFootChart>();
        var incident = new Dictionary<BrepVertexId, HashSet<BrepFaceId>>();
        var matchedFloorCarriers = new Dictionary<BrepEdgeId, bool>();
        foreach (var face in contacts)
        {
            if (!ReadChart(face.Face, out var chart) || !AtLevel(chart, face.Axis, face.Level))
                return false;
            foreach (var id in GetFaceEdgeIds(face.Face))
            {
                var edge = GetEdge(id);
                if (edge.StartVertex is { } a)
                    AddIncident(a, face.Face);
                if (edge.EndVertex is { } b)
                    AddIncident(b, face.Face);
            }
        }
        if (!incident.TryGetValue(geometry.Corner, out var cornerFan) || !cornerFan.Contains(end.Wall) ||
            !cornerFan.Contains(oppositeOpening.Face) || !cornerFan.Contains(arm.Opposite.Wall) || !cornerFan.Contains(end.OpeningWall))
            return false;

        if (!CheckRectangle(boundary[0], 0, 1, true, [end.Guide, end.OpeningRim, arm.Far.FloorStop]) ||
            !CheckRectangle(boundary[1], 0, 2, true, [end.Guide, arm.Far.WallStop, .. geometry.PostCorner]) ||
            !CheckRectangle(boundary[2], 1, 2, false, [arm.Opposite.Guide, .. geometry.PostCorner]) ||
            !CheckRectangle(boundary[3], 1, 2, false, [end.OpeningRim, geometry.OpeningCorner]) ||
            !CheckRectangle(boundary[4], 1, 2, false, [arm.Far.FloorStop, arm.Far.WallStop]))
            return false;

        for (var index = 0; index < Faces.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            if (boundary.Any(face => face.Face == id) || bores.ContainsKey(id) || detachedFaces.Contains(id))
                continue;
            if (!ReadChart(id, out var chart))
                return false;
            var face = GetFace(id);
            PostFootTrimBox? hull = null;
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is { } rim && rimBounds.TryGetValue((id, rim), out var rimBox))
                    {
                        hull = hull is { } original ? original.Hull(rimBox) : rimBox;
                        continue;
                    }
                    // Only the other opening wall has the original open near cap as a boundary.
                    if (!ReadTrim(id, chart, trim, id == arm.Opposite.OpeningWall, out _, out var start, out var stop))
                        return false;
                    var segment = start.Hull(stop);
                    hull = hull is { } box ? box.Hull(segment) : segment;
                }
            }
            if (hull is not { } foreign)
                return false;
            var margin = ForeignMargin(face);
            if (Separate(foreign.U, arm.Occupied.U, margin) || Separate(foreign.V, arm.Occupied.V, margin) ||
                Separate(foreign.H, arm.Occupied.H, margin))
                continue;
            if (id != arm.Opposite.OpeningWall || !AtLevel(chart, 1, 0) || foreign.U.High > 0)
                return false;
        }
        return true;

        void AddIncident(BrepVertexId vertex, BrepFaceId face)
        {
            if (!incident.TryGetValue(vertex, out var faces))
                incident.Add(vertex, faces = []);
            faces.Add(face);
        }

        bool ReadChart(BrepFaceId id, out PlacedPostFootChart chart)
        {
            if (charts.TryGetValue(id, out chart))
                return true;
            var face = GetFace(id);
            if (face.Plane is not { } plane || face.ModeledDomain is not { IsBounded: true } || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.ScrewSweepDefinition is not null ||
                face.DraftedSurface is not null || face.NativeScrewProvenance is not null || face.OffsetDefinition is not null)
                return false;
            var u = Project(plane, arm.U);
            var v = Project(plane, arm.V);
            var h = Project(plane, arm.H);
            // Each chart tangent is exactly an original placed axis. Thus the entire affine
            // domain has the enclosed normal level, without a model-distance snap of a tilted chart.
            if (Math.Abs(u.U) + Math.Abs(v.U) + Math.Abs(h.U) != 1 || Math.Abs(u.V) + Math.Abs(v.V) + Math.Abs(h.V) != 1 ||
                u.U * u.V != 0 || v.U * v.V != 0 || h.U * h.V != 0)
                return false;
            chart = new(plane, u, v, h);
            charts.Add(id, chart);
            return true;

            PlacedPostFootChartAxis Project(PlanarSurface3d plane, PlacedPostFootAxis axis) =>
                new(axis.Read(plane.Origin, arm.Anchor), axis.ChartSign(plane.AxisU), axis.ChartSign(plane.AxisV));
        }

        bool AtLevel(PlacedPostFootChart chart, int axis, double level)
        {
            var projection = chart.Along(axis);
            return projection.IsNormal && projection.Origin.TightSubtract(level).Magnitude <= arm.Roundoff;
        }

        bool CheckRectangle(PlacedPostFootBoundary support, int x, int y, bool inside, BrepEdgeId[] allowed)
        {
            var chart = charts[support.Face];
            var face = GetFace(support.Face);
            if (CertifiedFaceTrims.TryCreate(this, face, cancellationToken: token) is not { } trims)
                return false;
            var horizontal = Along(limits, x);
            var vertical = Along(limits, y);
            var world = arm.Anchor.Along(Axis(support.Axis).Direction, support.Level)
                .Along(Axis(x).Direction, horizontal.Low / 2 + horizontal.High / 2)
                .Along(Axis(y).Direction, vertical.Low / 2 + vertical.High / 2);
            if (trims.Classify(new Bounds2d(chart.Plane.GetParameters(world))) != inside)
                return false;
            var authorized = new HashSet<BrepVertexId>();
            foreach (var id in allowed)
            {
                var edge = GetEdge(id);
                if (edge.StartVertex is { } a)
                    authorized.Add(a);
                if (edge.EndVertex is { } b)
                    authorized.Add(b);
            }
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is { } rim && rimBounds.TryGetValue((support.Face, rim), out var rimBox))
                    {
                        var margin = ForeignMargin(face);
                        if (!Separate(Along(rimBox, x), horizontal, margin) && !Separate(Along(rimBox, y), vertical, margin))
                            return false;
                        continue;
                    }
                    if (!ReadTrim(support.Face, chart, trim, true, out var id, out var start, out var stop))
                        return false;
                    var bounds = start.Hull(stop);
                    var a = Along(bounds, x);
                    var b = Along(bounds, y);
                    if (Separate(a, horizontal, 0) || Separate(b, vertical, 0))
                        continue;
                    var outsideOpen = a.High <= horizontal.Low || inside && a.Low >= horizontal.High || b.High <= vertical.Low;
                    var edge = GetEdge(id);
                    if (!outsideOpen || !allowed.Contains(id) &&
                        !EndpointOnly(edge.StartVertex, start, stop) && !EndpointOnly(edge.EndVertex, stop, start))
                        return false;
                }
            }
            return true;

            bool EndpointOnly(BrepVertexId? vertex, PostFootTrimBox on, PostFootTrimBox away) =>
                vertex is { } id && authorized.Contains(id) &&
                (Along(on, x) == (RoundedInterval)horizontal.Low && Along(away, x).High < horizontal.Low ||
                 inside && Along(on, x) == (RoundedInterval)horizontal.High && Along(away, x).Low > horizontal.High ||
                 Along(on, y) == (RoundedInterval)vertical.Low && Along(away, y).High < vertical.Low);
        }

        bool ReadTrim(BrepFaceId owner, PlacedPostFootChart chart, BrepTrim trim, bool permitOriginalSeam,
            out BrepEdgeId id, out PostFootTrimBox start, out PostFootTrimBox stop)
        {
            id = default;
            start = stop = default;
            if (trim.Edge is not { } found || trim.ParameterCurve is not { } parameters)
                return false;
            var edge = GetEdge(found);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                BrepCurveGeometry.ReadExactAffineSpline(parameters, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } uv ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } carrier)
                return false;
            // The floor guide's two stored stations independently fix its entire affine
            // trim. A one-ulp UV edit must not become a support level through inverse rounding.
            if (owner == end.Floor && (found == end.Guide || found == arm.Opposite.Guide) &&
                (!MatchesFloorStation(0) || !MatchesFloorStation(1)))
                return false;
            if (!certified.Contains(found))
            {
                if (GetRadialEdgeUses(found) is not [var first, var second] || first.Face == second.Face ||
                    !Authored(first) || !Authored(second) || !TryBoundEdgeTrimGap(found, tolerance, out _, token))
                    return false;
                certified.Add(found);
            }
            id = found;
            start = ReadEnd(a, uv.ControlPoints[0], carrier.ControlPoints[0]);
            stop = ReadEnd(b, uv.ControlPoints[1], carrier.ControlPoints[1]);
            return start.U.IsFinite && start.V.IsFinite && start.H.IsFinite && stop.U.IsFinite && stop.V.IsFinite && stop.H.IsFinite;

            bool MatchesFloorStation(int index)
            {
                var control = uv.ControlPoints[index];
                return chart.Plane.Evaluate(control.X, control.Y) == carrier.ControlPoints[index];
            }

            bool Authored(BrepEdgeUseReference use) => GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex) is
                { Edge: { } original, ParameterCurve: not null } && original == found;

            PostFootTrimBox ReadEnd(BrepVertexId vertex, Point3d uvPoint, Point3d space) =>
                new(ReadAxis(0, vertex, uvPoint, space), ReadAxis(1, vertex, uvPoint, space), ReadAxis(2, vertex, uvPoint, space));

            RoundedInterval ReadAxis(int axis, BrepVertexId vertex, Point3d uvPoint, Point3d space)
            {
                var component = chart.Along(axis);
                var range = component.Read(uvPoint).Hull(Axis(axis).Read(space, arm.Anchor));
                if (!permitOriginalSeam || !incident.TryGetValue(vertex, out var fan))
                    return range;
                var vertexPoint = GetVertex(vertex).Point;
                // Compare to the original endpoint as well as to its chart. Only an exact
                // whole carrier on the floor can supply a rounded interior window endpoint.
                if (space != vertexPoint && !MatchesWholeFloorCarrier(found, edge))
                    return range;
                foreach (var contact in contacts)
                {
                    if (contact.Axis != axis || !fan.Contains(contact.Face) || range.TightSubtract(contact.Level).Magnitude > arm.Roundoff)
                        continue;
                    var physicalLevel = Axis(axis).Read(charts[contact.Face].Plane.Origin, arm.Anchor);
                    if (range.TightSubtract(physicalLevel).Magnitude > arm.Roundoff)
                        continue;
                    if (component.IsNormal ? contact.Face == owner : HasOriginalSeam(contact, vertex, uvPoint))
                        return contact.Level;
                }
                return range;
            }

            bool HasOriginalSeam(PlacedPostFootBoundary contact, BrepVertexId at, Point3d point)
            {
                var component = chart.Along(contact.Axis);
                var uses = GetRadialEdgeUses(found);
                var occurrence = uses[0].Face == owner ? uses[0] : uses[1];
                if (occurrence.Face != owner)
                    return false;
                var loop = GetLoop(GetFace(owner).Loops[occurrence.LoopIndex]);
                var slot = occurrence.TrimIndex;
                // A radial seam that has moved one of its UV ends cannot borrow an
                // endpoint projection from a neighbor or an independently rounded vertex.
                if (SharesSupport(found))
                    return VerifiedIso(uv, found, slot);
                foreach (var index in Neighbors(slot))
                {
                    var adjacent = loop.GetTrim(index);
                    if (adjacent.Edge is not { } adjacentId || !SharesSupport(adjacentId) ||
                        !FindEndpoint(adjacent, at, out var adjoiningUv) ||
                        component.TransverseParameter(point) != component.TransverseParameter(adjoiningUv) ||
                        !TryReadUv(adjacent, adjacentId, out var adjacentCurve) || !VerifiedIso(adjacentCurve, adjacentId, index))
                        continue;
                    return true;
                }
                return false;

                bool SharesSupport(BrepEdgeId seam) => GetRadialEdgeUses(seam) is [var first, var second] &&
                    (first.Face == owner && InSameClass(second.Face) || second.Face == owner && InSameClass(first.Face));

                bool InSameClass(BrepFaceId peer) => contacts.Any(item => item.Face == peer && item.Axis == contact.Axis && item.Level == contact.Level);

                bool VerifiedIso(BSplineCurve curve, BrepEdgeId id, int index)
                {
                    var first = component.TransverseParameter(curve.ControlPoints[0]);
                    var second = component.TransverseParameter(curve.ControlPoints[1]);
                    var seam = GetEdge(id);
                    if (first != second || seam.StartVertex is not { } from || seam.EndVertex is not { } to ||
                        !OnPhysicalLevel(from, seam.Curve.Evaluate(seam.Interval.Min)) ||
                        !OnPhysicalLevel(to, seam.Curve.Evaluate(seam.Interval.Max)))
                        return false;
                    // A rounded inverse of either the support origin or a stored vertex
                    // can itself equal a shifted UV. Rely on both original loop joins.
                    var joinedFrom = false;
                    var joinedTo = false;
                    foreach (var neighbor in Neighbors(index))
                    {
                        var item = loop.GetTrim(neighbor);
                        joinedFrom |= FindEndpoint(item, from, out var next) && first == component.TransverseParameter(next);
                        joinedTo |= FindEndpoint(item, to, out var last) && first == component.TransverseParameter(last);
                    }
                    return joinedFrom && joinedTo;

                    bool OnPhysicalLevel(BrepVertexId vertex, Point3d spatial) =>
                        (spatial == GetVertex(vertex).Point || MatchesWholeFloorCarrier(id, seam)) &&
                        Axis(contact.Axis).Read(spatial, charts[contact.Face].Plane.Origin).Magnitude <= arm.Roundoff;
                }

                bool FindEndpoint(BrepTrim trim, BrepVertexId on, out Point3d parameter)
                {
                    parameter = default;
                    if (trim.Edge is not { } id || !TryReadUv(trim, id, out var curve))
                        return false;
                    var edge = GetEdge(id);
                    var control = edge.StartVertex == on ? 0 : edge.EndVertex == on ? 1 : -1;
                    if (control < 0)
                        return false;
                    parameter = curve.ControlPoints[control];
                    return true;
                }

                int[] Neighbors(int index) => [(index + loop.TrimCount - 1) % loop.TrimCount, (index + 1) % loop.TrimCount];
            }
        }

        bool TryReadUv(BrepTrim trim, BrepEdgeId id, [NotNullWhen(true)] out BSplineCurve? curve)
        {
            curve = trim.ParameterCurve is { } parameters ? BrepCurveGeometry.ReadExactAffineSpline(parameters, GetEdge(id).Interval) : null;
            return curve is { Degree: 1, ControlPoints.Length: 2 };
        }

        bool MatchesWholeFloorCarrier(BrepEdgeId id, BrepEdge edge)
        {
            if (matchedFloorCarriers.TryGetValue(id, out var matches))
                return matches;
            matches = false;
            foreach (var use in GetRadialEdgeUses(id))
            {
                if (use.Face != end.Floor || edge.Curve is not LineSegment3d line || edge.Interval == new ParameterInterval(0, 1))
                    continue;
                var floor = GetFace(end.Floor);
                var trim = GetLoop(floor.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var authored = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                if (authored is not LineSegment3d uv)
                    continue;
                var plane = charts[end.Floor].Plane;
                matches = plane.Evaluate(uv.Start.X, uv.Start.Y) == line.Start && plane.Evaluate(uv.End.X, uv.End.Y) == line.End;
            }
            matchedFloorCarriers.Add(id, matches);
            return matches;
        }

        PlacedPostFootAxis Axis(int axis) => axis == 0 ? arm.U : axis == 1 ? arm.V : arm.H;

        PostFootTrimBox ProjectBox(Bounds3d box) => new(arm.U.Read(box, arm.Anchor), arm.V.Read(box, arm.Anchor), arm.H.Read(box, arm.Anchor));

        double ForeignMargin(BrepFace face) => ((RoundedInterval)Math.Max(Tolerance, face.Tolerance)).TightMultiply(2).High;

        static RoundedInterval Along(PostFootTrimBox box, int axis) => axis == 0 ? box.U : axis == 1 ? box.V : box.H;

        static bool Separate(RoundedInterval first, RoundedInterval second, double margin) =>
            first.TightAdd(margin).High < second.Low || first.TightSubtract(margin).Low > second.High;
    }
}
