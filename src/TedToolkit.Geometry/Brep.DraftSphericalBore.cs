// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spherical bored-slab replacement-support cases in offset/offset_executive/reach.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryDraftSphericalBore(IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface> drafts, double tolerance,
        CancellationToken cancellationToken)
    {
        if (drafts.Count != 1)
            return null;
        var (wallId, draft) = drafts.Single();
        if (draft.Support is not ConeSurface3d cone || draft.UsesOutwardNormal == (ReadDraftNetSense(draft.OriginalForm, cone.Frame) > 0))
            return null;
        var wall = GetFace(wallId);
        if (wall.Loops.Length != 1 || GetLoop(wall.Loops[0]).TrimCount != 4)
            return null;
        var wallLoop = GetLoop(wall.Loops[0]);
        var rims = new List<(BrepEdgeId Edge, BrepFaceId Face, SphereFaceLabel Sphere, double Station)>();
        var adjacentPlanes = new HashSet<BrepFaceId>();
        bool? wallAlongU = null;
        foreach (var use in wallLoop.Edges)
        {
            foreach (var adjacent in GetRadialEdgeUses(use.Edge))
            {
                if (adjacent.Face == wallId)
                    continue;
                if (GetFace(adjacent.Face).SurfaceLabel is not SphereFaceLabel sphere)
                {
                    adjacentPlanes.Add(adjacent.Face);
                    continue;
                }
                var (start, end) = ReadDraftUv(use.ParameterCurve);
                var alongU = Math.Abs(start.X - end.X) < Math.Abs(start.Y - end.Y);
                if (wallAlongU is { } previous && alongU != previous)
                    return null;
                wallAlongU = alongU;
                rims.Add((use.Edge, adjacent.Face, sphere, alongU ? start.X : start.Y));
            }
        }
        if (rims.Count != 2 || rims[0].Face == rims[1].Face || rims[0].Station == rims[1].Station || wallAlongU is not { } axialU)
            return null;

        var axis = cone.Frame.ZAxis;
        var center = cone.Frame.ToLocal(rims[0].Sphere.Frame.Origin);
        var radius = rims[0].Sphere.Radius;
        var roundoff = CertifiedGeometry.Gamma(256) * Math.Max(1, Math.Max(radius, cone.Frame.Origin.MaximumMagnitude));
        if (double.Hypot(center.X, center.Y) > roundoff ||
            rims[1].Sphere.Frame.Origin.OffsetFrom(rims[0].Sphere.Frame.Origin).Length > roundoff ||
            Math.Abs(rims[1].Sphere.Radius - radius) > roundoff)
            return null;

        var (sin, cos) = Math.SinCos(cone.HalfAngleRadians);
        var distance = Math.FusedMultiplyAdd(center.Z, sin, cone.RadiusAtOrigin * cos);
        if (Math.Abs(distance) >= radius - tolerance)
            throw new InvalidOperationException("The drafted bore no longer has two distinct rims on the sphere.");
        var station = Math.FusedMultiplyAdd(-distance, sin, center.Z);
        var reach = CircularLineIntersection.HalfChordLength(radius, Math.Abs(distance)) * cos;
        var lower = station - reach;
        var upper = station + reach;
        var lowerRadius = Math.FusedMultiplyAdd(lower, cone.Slope, cone.RadiusAtOrigin);
        var upperRadius = Math.FusedMultiplyAdd(upper, cone.Slope, cone.RadiusAtOrigin);
        if (lowerRadius <= tolerance || upperRadius <= tolerance)
            throw new InvalidOperationException("The drafted bore closes at the sphere.");

        var wallForm = draft.Form;
        var wallDomain = wall.Surface.ActiveSurfaceBounds;
        var axial = DraftAxisDomain(wallDomain, axialU);
        var angle = DraftAxisDomain(wallDomain, !axialU);
        if (axial.Min != Math.Min(rims[0].Station, rims[1].Station) || axial.Max != Math.Max(rims[0].Station, rims[1].Station) ||
            (axialU ? wallForm.DegreeU : wallForm.DegreeV) != 1 || (axialU ? wallForm.ControlPointCountU : wallForm.ControlPointCountV) != 2)
            return null;
        var height0 = Height(DraftIso(wallForm, !axialU, angle.Min).Evaluate(axial.Min));
        var height1 = Height(DraftIso(wallForm, !axialU, angle.Min).Evaluate(axial.Max));
        if (Math.Abs(height1 - height0) <= tolerance || !HasAffineDraftHeight(wallForm, axialU, axis, cone.Frame.Origin, height0, height1, roundoff))
            return null;
        rims.Sort((a, b) => height1 > height0 ? a.Station.CompareTo(b.Station) : b.Station.CompareTo(a.Station));
        var newStations = new Dictionary<BrepEdgeId, double> { [rims[0].Edge] = AtHeight(lower), [rims[1].Edge] = AtHeight(upper) };
        var axialTarget = new ParameterInterval(Math.Min(newStations[rims[0].Edge], newStations[rims[1].Edge]),
            Math.Max(newStations[rims[0].Edge], newStations[rims[1].Edge]));
        var maxRadius = Math.Max(Math.Max(lowerRadius, upperRadius), rims.Max(rim =>
            GetVertex(GetEdge(rim.Edge).StartVertex!.Value).Point.OffsetFrom(cone.Frame.Origin).Cross(axis).Length));

        var planes = new Dictionary<BrepFaceId, PlanarSurface3d>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == wallId || rims.Any(rim => rim.Face == id))
                continue;
            if (ReadJoinPlane(_faces[i]) is not { } plane || Math.Abs(plane.Normal.Dot(axis)) > 1e-12)
                return null;
            var axisGap = Math.Abs(cone.Frame.Origin.OffsetFrom(plane.Origin).Dot(plane.Normal));
            if (adjacentPlanes.Contains(id) ? axisGap > roundoff : axisGap <= maxRadius + tolerance)
                return null;
            planes.Add(id, plane);
        }

        var vertices = _vertices.ToArray();
        var edges = _edges.ToArray();
        var loops = _loops.ToArray();
        var faces = _faces.ToArray();
        var movedEdges = new HashSet<BrepEdgeId>();
        var movedVertices = new HashSet<BrepVertexId>();
        wallForm = ExtendDraftAxis(wallForm, axialU, axialTarget).Extract(DraftBounds(axialU, axialTarget, angle));
        var wallTrims = new BrepTrim[wallLoop.TrimCount];
        for (var i = 0; i < wallTrims.Length; i++)
        {
            var trim = wallLoop.GetTrim(i);
            if (trim.Edge is not { } id)
                return null;
            var edge = GetEdge(id);
            var (start, end) = ReadDraftUv(trim.ParameterCurve);
            var startAngle = DraftCoordinate(start, !axialU);
            var endAngle = DraftCoordinate(end, !axialU);
            var startHeight = DraftCoordinate(start, axialU);
            var endHeight = DraftCoordinate(end, axialU);
            if (newStations.TryGetValue(id, out var height))
            {
                if (startHeight != endHeight || Math.Min(startAngle, endAngle) != angle.Min || Math.Max(startAngle, endAngle) != angle.Max)
                    return null;
                var profile = DraftIso(wallForm, axialU, height).Extract(new(Math.Min(startAngle, endAngle), Math.Max(startAngle, endAngle)));
                var centerAtRim = cone.Frame.Origin.Along(axis, Height(profile.Evaluate(profile.DomainStart)));
                ICurve3d? label = edge.CurveLabel is Circle3d sourceCircle
                    ? new Circle3d(sourceCircle.Frame.Translate(centerAtRim.OffsetFrom(sourceCircle.Center)),
                        profile.Evaluate(profile.DomainStart).OffsetFrom(centerAtRim).Length) : null;
                MoveEdge(id, profile, startAngle > endAngle, label);
                wallTrims[i] = trim with { ParameterCurve = DraftUvLine(axialU, height, height, startAngle, endAngle, edge.Interval) };
            }
            else
            {
                if (startAngle != endAngle || startAngle != angle.Min && startAngle != angle.Max ||
                    Math.Min(startHeight, endHeight) != axial.Min || Math.Max(startHeight, endHeight) != axial.Max)
                    return null;
                var startStation = MoveStation(startHeight);
                var endStation = MoveStation(endHeight);
                var ruling = DraftIso(wallForm, !axialU, startAngle);
                MoveEdge(id, ruling, startStation > endStation, null);
                wallTrims[i] = trim with { ParameterCurve = DraftUvLine(axialU, startStation, endStation, startAngle, startAngle, edge.Interval) };
            }
        }
        loops[wall.Loops[0].Index] = new(wallTrims);
        faces[wallId.Index] = new BrepFace(wallForm, wall.Loops.ToArray(), wall.FirstSideIsReversed, wall.MassAttribute,
            surfaceLabel: new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)).WithTolerance(wall.Tolerance).WithDraftedSurface(draft);

        for (var i = 0; i < rims.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var rim = rims[i];
            RebuildSphericalRim(rim.Face, rim.Edge, rim.Sphere, i == 0 ? lower : upper, cone.Frame, tolerance, MoveEdge, loops, faces);
        }
        foreach (var (id, plane) in planes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(id);
            var bounds = face.Surface.ActiveSurfaceBounds;
            var changed = false;
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                var trims = new BrepTrim[loop.TrimCount];
                var changedLoop = false;
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = trims[i] = loop.GetTrim(i);
                    if (trim.Edge is not { } edge || !movedEdges.Contains(edge))
                        continue;
                    var uv = ProjectControlBoundary(edges[edge.Index], plane, bounds, edge);
                    foreach (var control in uv.ControlPoints)
                        bounds = bounds.Include(new(control.X, control.Y));
                    trims[i] = trim with { ParameterCurve = uv };
                    changedLoop = true;
                }
                if (changedLoop)
                    loops[loopId.Index] = new(trims, loop.Vertex);
                changed |= changedLoop;
            }
            if (changed)
                faces[id.Index] = new BrepFace(plane, bounds, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute).WithTolerance(face.Tolerance);
        }
        for (var i = 0; i < edges.Length; i++)
        {
            if (!movedEdges.Contains(new(i)) && (edges[i].StartVertex is { } start && movedVertices.Contains(start) ||
                edges[i].EndVertex is { } end && movedVertices.Contains(end)))
                return null;
        }
        var result = new Brep(vertices, edges, loops, faces, _shells, _regions, tolerance: tolerance);
        if (result.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The drafted spherical bore does not form a closed boundary.");
        return result;

        double Height(Point3d point) => point.OffsetFrom(cone.Frame.Origin).Dot(axis);
        double AtHeight(double height) => axial.Evaluate((height - height0) / (height1 - height0));
        double MoveStation(double from) => from == rims[0].Station
            ? newStations[rims[0].Edge] : newStations[rims[1].Edge];

        void MoveEdge(BrepEdgeId id, BSplineCurve curve, bool reversed, ICurve3d? label)
        {
            var edge = GetEdge(id);
            curve = (reversed ? curve.Reverse() : curve).Reparameterize(edge.Interval);
            if (movedEdges.Add(id))
                edges[id.Index] = edge with { Curve = curve, CurveLabel = label };
            else if (!curve.FitsAlignedCurve((BSplineCurve)edges[id.Index].Curve, tolerance))
                throw new InvalidOperationException("The two uses of a drafted seam do not coincide.");
            Place(edge.StartVertex!.Value, curve.Evaluate(edge.Interval.Min));
            Place(edge.EndVertex!.Value, curve.Evaluate(edge.Interval.Max));
        }

        void Place(BrepVertexId id, Point3d point)
        {
            if (!movedVertices.Contains(id) && _vertices[id.Index].Point.OffsetFrom(point).Length <= tolerance / 16)
                return;
            if (movedVertices.Add(id))
                vertices[id.Index] = vertices[id.Index] with { Point = point };
            else if (vertices[id.Index].Point.OffsetFrom(point).Length > tolerance)
                throw new InvalidOperationException("The drafted edges do not share a vertex.");
        }
    }

    private static bool HasAffineDraftHeight(BSplineSurface surface, bool alongU, Vector3d axis, Point3d origin,
        double low, double high, double roundoff)
    {
        var count = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        for (var i = 0; i < count; i++)
        {
            var a = alongU ? i : i * 2;
            var b = alongU ? i + count : i * 2 + 1;
            if (!surface.Weights.IsEmpty && surface.Weights[a] != surface.Weights[b] ||
                Math.Abs(surface.ControlPoints[a].OffsetFrom(origin).Dot(axis) - low) > roundoff ||
                Math.Abs(surface.ControlPoints[b].OffsetFrom(origin).Dot(axis) - high) > roundoff)
                return false;
        }
        return true;
    }

    private static BSplineSurface ExtendDraftAxis(BSplineSurface surface, bool alongU, ParameterInterval target)
    {
        var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        return surface.ExtendToParameter(target.Min, axis).ExtendToParameter(target.Max, axis);
    }

    private static Bounds2d DraftBounds(bool alongU, ParameterInterval along, ParameterInterval across) =>
        alongU ? new(along, across) : new(across, along);

    private static ParameterInterval DraftAxisDomain(Bounds2d bounds, bool alongU) => alongU ? bounds.U : bounds.V;

    private static BSplineCurve DraftIso(BSplineSurface surface, bool alongU, double fixedParameter) =>
        alongU ? surface.CreateIsoCurveAtU(fixedParameter) : surface.CreateIsoCurveAtV(fixedParameter);

    private static double DraftCoordinate(Point3d point, bool alongU) => alongU ? point.X : point.Y;

    private static (Point3d Start, Point3d End) ReadDraftUv(ICurve3d uv)
    {
        var span = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
        if (ReadBooleanSpline(uv, span) is not { } spline || !IsAffineBooleanEdge(spline))
            throw new NotSupportedException("The drafted rim and its incident meridians require affine UV trims.");
        return (spline.Evaluate(span.Min), spline.Evaluate(span.Max));
    }

    private static BSplineCurve DraftUvLine(bool alongU, double from, double to, double a, double b, ParameterInterval span)
    {
        Point3d start = alongU ? new(from, a, 0) : new(a, from, 0);
        Point3d end = alongU ? new(to, b, 0) : new(b, to, 0);
        return new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(span);
    }
}
