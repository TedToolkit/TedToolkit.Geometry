// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/planar_disjoint.rs in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static BrepInteriorOverlap ProvePlanarInteriorOverlap(InteriorOperand a, InteriorOperand b, double scale,
        CancellationToken cancellationToken)
    {
        if (!a.Bounds.TryIntersect(b.Bounds, out var overlap))
            return BrepInteriorOverlap.Disjoint;
        var zone = Math.Max(DefaultTolerance, Math.Max(a.Body.Tolerance, b.Body.Tolerance));
        var epsilon = 1e-9 * scale;
        var region = overlap.Expand(16 * zone);
        var first = ReadInteriorPolygons(a, region, b.Bounds.Expand(16 * zone), epsilon, cancellationToken);
        var second = ReadInteriorPolygons(b, region, a.Bounds.Expand(16 * zone), epsilon, cancellationToken);
        if (first is null || second is null)
            return BrepInteriorOverlap.Undetermined;

        var ambiguous = false;
        if (InspectPoints(first, b, second) || InspectPoints(second, a, first))
            return BrepInteriorOverlap.Overlaps;
        foreach (var f in first)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var box = f.Bounds.Expand(2 * zone);
            foreach (var g in second)
            {
                if (!box.TryIntersect(g.Bounds, out _))
                    continue;
                var verdict = CheckPolygonFacePair(f, g, first, second, zone, epsilon, cancellationToken);
                if (verdict == BrepInteriorOverlap.Overlaps)
                    return verdict;
                ambiguous |= verdict == BrepInteriorOverlap.Undetermined;
            }
        }
        return ambiguous ? BrepInteriorOverlap.Undetermined : BrepInteriorOverlap.Disjoint;

        bool InspectPoints(InteriorPolygon[] faces, InteriorOperand other, InteriorPolygon[] opposite)
        {
            var vertices = new HashSet<Point3d>();
            var edges = new HashSet<BrepEdgeId>();
            var preparation = other.Body.PrepareRayQueries();
            foreach (var face in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var p in face.Loops.SelectMany(loop => loop))
                    if (vertices.Add(p) && Inside(p))
                        return true;
                foreach (var edge in face.Edges)
                {
                    if (edge.Synthetic || !edges.Add(edge.Edge))
                        continue;
                    cancellationToken.ThrowIfCancellationRequested();
                    var along = edge.End.OffsetFrom(edge.Start);
                    var length = along.Length;
                    if (!(double.IsFinite(length) && length > epsilon))
                    {
                        ambiguous = true;
                        continue;
                    }
                    var edgeBox = new Bounds3d(edge.Start, edge.End).Expand(epsilon);
                    var stations = new List<double> { 0, 1 };
                    foreach (var target in opposite)
                    {
                        var denom = along.Dot(target.Plane.Normal);
                        if (Math.Abs(denom) <= 1e-12 * length || !edgeBox.TryIntersect(target.Bounds, out _))
                            continue;
                        var at = -ContactHeight(target.Plane, edge.Start) / denom;
                        if (0 < at && at < 1)
                            stations.Add(at);
                    }
                    SortUnique(stations, Math.Max(epsilon / length, 1e-12));
                    for (var i = 1; i < stations.Count; i++)
                        if ((stations[i] - stations[i - 1]) * length > epsilon &&
                            Inside(edge.Start.Along(along, (stations[i] + stations[i - 1]) / 2)))
                            return true;
                }
                if (FindPolygonInteriorPoint(face, epsilon, cancellationToken) is { } witness)
                {
                    if (Inside(witness))
                        return true;
                }
                else
                    ambiguous = true;
            }
            return false;

            bool Inside(Point3d point)
            {
                if (!other.Bounds.Expand(epsilon).Contains(point))
                    return false;
                var classification = ClassifyStrictInteriorPoint(other.Body, preparation, opposite, point, epsilon);
                ambiguous |= classification == InteriorPoint.Unknown;
                return classification == InteriorPoint.Inside;
            }
        }
    }

    private static InteriorPolygon[]? ReadInteriorPolygons(InteriorOperand operand, Bounds3d region, Bounds3d opposite,
        double epsilon, CancellationToken cancellationToken)
    {
        var output = new List<InteriorPolygon>();
        foreach (var face in operand.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!face.Bounds.TryIntersect(region, out _))
                continue;
            if (output.Count >= 256 || face.Support is not { } support || face.OutwardIsReversed is not { } reversed ||
                !Frame3d.TryCreateAxes(support.Plane.Normal, null, out var normal, out var u, out var v))
                return null;
            if (reversed)
            {
                normal = normal.Scale(-1);
                (u, v) = (v, u);
            }
            var plane = new Plane3d(ContactFoot(support.Plane, face.Bounds.Midpoint), normal);
            if (ReadInteriorPolygon(operand.Body, face, plane, u, v, opposite, epsilon) is not { } polygon)
                return null;
            output.Add(polygon);
        }
        return output.ToArray();
    }

    private static InteriorPolygon? ReadInteriorPolygon(Brep body, InteriorFace face, Plane3d plane, Vector3d u, Vector3d v,
        Bounds3d opposite, double epsilon)
    {
        var loops = new List<Point3d[]>();
        var edges = new List<InteriorPolygonEdge>();
        var omitted = new List<Bounds3d>();
        foreach (var id in face.Entity.Loops)
        {
            var loop = body.GetLoop(id);
            if (loop.TrimCount == 0)
                return null;
            var members = new InteriorPolygonEdge[loop.TrimCount];
            var hasCurve = false;
            for (var i = 0; i < members.Length; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edgeId)
                    return null;
                var edge = body.GetEdge(edgeId);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || edge.Curve is null)
                    return null;
                var a = body.GetVertex(trim.IsReversed ? end : start).Point;
                var b = body.GetVertex(trim.IsReversed ? start : end).Point;
                if (!a.IsFinite || !b.IsFinite)
                    return null;
                var synthetic = !IsInteriorLine(edge);
                hasCurve |= synthetic;
                members[i] = new(edgeId, a, b, Project(a), Project(b), synthetic);
            }
            if (hasCurve || members.Length < 3)
            {
                var loopBox = Bounds3d.Empty;
                var boxes = new Bounds3d[members.Length];
                for (var i = 0; i < boxes.Length; i++)
                {
                    var member = members[i];
                    var edge = body.GetEdge(member.Edge);
                    var own = new Bounds3d(member.Start, member.End);
                    if (member.Synthetic)
                    {
                        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { } spline)
                            foreach (var point in spline.ControlPoints)
                                own = own.Include(point);
                        else if (TryReadInteriorConic(edge) is not null)
                            own = own.Union(body.GetEdgeBounds(member.Edge));
                        else
                            return null;
                    }
                    boxes[i] = own.Expand(epsilon + edge.Tolerance);
                    loopBox = loopBox.Union(boxes[i]);
                }
                if (!loopBox.TryIntersect(opposite, out _))
                {
                    omitted.Add(loopBox);
                    continue;
                }
                if (members.Length < 3)
                    return null;
                for (var i = 0; i < members.Length; i++)
                    if (members[i].Synthetic)
                    {
                        if (boxes[i].TryIntersect(opposite, out _))
                            return null;
                        omitted.Add(boxes[i]);
                    }
            }
            for (var i = 0; i < members.Length; i++)
            {
                var member = members[i];
                var next = members[(i + 1) % members.Length];
                if (member.End.OffsetFrom(next.Start).Length > epsilon || !(member.End.OffsetFrom(member.Start).Length > 1e-12) ||
                    Math.Abs(ContactHeight(plane, member.Start)) > epsilon)
                    return null;
            }
            loops.Add(members.Select(edge => edge.Start).ToArray());
            edges.AddRange(members);
        }
        return loops.Count > 0 ? new(face.Id, plane, u, v, face.Bounds, loops.ToArray(), edges.ToArray(), omitted.ToArray()) : null;

        Vector2d Project(Point3d point)
        {
            var offset = point.OffsetFrom(plane.Origin);
            return new(offset.Dot(u), offset.Dot(v));
        }
    }

    private static InteriorPoint ClassifyStrictInteriorPoint(Brep body, PreparedBrepRayQueries preparation,
        InteriorPolygon[] polygons, Point3d point, double epsilon)
    {
        var closest = double.PositiveInfinity;
        var second = double.PositiveInfinity;
        InteriorPolygon? nearest = null;
        foreach (var polygon in polygons)
        {
            var uv = polygon.Project(point);
            var height = Math.Abs(ContactHeight(polygon.Plane, point));
            var distance = PolygonContains(polygon.Segments, uv, 0) != InteriorPoint.Outside ? height :
                double.Hypot(height, PolygonClearance(polygon.Segments, uv));
            if (distance <= epsilon)
                return InteriorPoint.Boundary;
            if (distance < closest)
            {
                second = closest;
                closest = distance;
                nearest = polygon;
            }
            else
                second = Math.Min(second, distance);
        }
        var zone = body.Tolerance;
        var tolerance = closest > 2 * zone ? zone : Math.Max(.25 * closest, .25 * epsilon);
        if (body.FindPointBoundary(point, tolerance, 0, preparation) is null &&
            body.ClassifyPoint(point, includeBoundary: false, tolerance: tolerance, bodyTolerance: 0).Region is { } region)
            return body.GetRegion(region).IsVoid ? InteriorPoint.Outside : InteriorPoint.Inside;

        if (nearest is not null && closest <= 2 * zone && closest + epsilon < second &&
            PolygonContains(nearest.Segments, nearest.Project(point), epsilon) == InteriorPoint.Inside)
        {
            var height = ContactHeight(nearest.Plane, point);
            if (Math.Abs(height) > epsilon)
                return height < 0 ? InteriorPoint.Inside : InteriorPoint.Outside;
        }
        return InteriorPoint.Unknown;
    }

    private static BrepInteriorOverlap CheckPolygonFacePair(InteriorPolygon a, InteriorPolygon b, InteriorPolygon[] first,
        InteriorPolygon[] second, double zone, double epsilon, CancellationToken cancellationToken)
    {
        var (bMin, bMax) = ReadHeights(b, a.Plane);
        var (aMin, aMax) = ReadHeights(a, b.Plane);
        var normalDot = a.Plane.Normal.Dot(b.Plane.Normal);
        var coplanar = Math.Max(Math.Abs(bMin), Math.Abs(bMax)) <= epsilon && Math.Max(Math.Abs(aMin), Math.Abs(aMax)) <= epsilon;
        if (coplanar && normalDot > 0 || bMax < -epsilon && bMax >= -2 * zone && normalDot < -.9999)
        {
            var projected = b.Edges.Select(edge => new PolygonSegment(a.Project(edge.Start), a.Project(edge.End))).ToArray();
            var overlaps = PolygonInteriorsOverlap(a.Segments, projected, epsilon, cancellationToken);
            if (!overlaps.HasValue)
                return BrepInteriorOverlap.Undetermined;
            if (overlaps.Value)
                return BrepInteriorOverlap.Overlaps;
        }
        if (coplanar || bMin > epsilon || bMax < -epsilon || aMin > epsilon || aMax < -epsilon)
            return BrepInteriorOverlap.Disjoint;

        var cross = a.Plane.Normal.Cross(b.Plane.Normal);
        var length = cross.Length;
        if (!(length > 1e-12 && double.IsFinite(length)))
            return BrepInteriorOverlap.Undetermined;
        var dir = cross.Divide(length);
        var across = dir.Cross(a.Plane.Normal);
        var origin = a.Plane.Origin.Along(across, -ContactHeight(b.Plane, a.Plane.Origin) / across.Dot(b.Plane.Normal));
        if (!origin.IsFinite || Math.Abs(ContactHeight(a.Plane, origin)) > 10 * epsilon ||
            Math.Abs(ContactHeight(b.Plane, origin)) > 10 * epsilon)
            return BrepInteriorOverlap.Undetermined;
        var one = ClipPolygonLine(a, origin, dir, epsilon);
        var two = ClipPolygonLine(b, origin, dir, epsilon);
        if (one is null || two is null)
            return BrepInteriorOverlap.Undetermined;
        var result = BrepInteriorOverlap.Disjoint;
        foreach (var x in one)
            foreach (var y in two)
            {
                if (Math.Min(x.To, y.To) - Math.Max(x.From, y.From) <= epsilon)
                    continue;
                if (x.Edge is null && y.Edge is null)
                    return BrepInteriorOverlap.Overlaps;
                var check = x.Edge is null ? InspectBoundarySpan(a.Plane.Normal, b, y, second, epsilon) :
                    y.Edge is null ? InspectBoundarySpan(b.Plane.Normal, a, x, first, epsilon) : BrepInteriorOverlap.Disjoint;
                if (check == BrepInteriorOverlap.Overlaps)
                    return check;
                if (check == BrepInteriorOverlap.Undetermined)
                    result = check;
            }
        return result;

        static (double Min, double Max) ReadHeights(InteriorPolygon face, Plane3d plane)
        {
            var lo = double.PositiveInfinity;
            var hi = double.NegativeInfinity;
            foreach (var edge in face.Edges)
            {
                var height = ContactHeight(plane, edge.Start);
                lo = Math.Min(lo, height);
                hi = Math.Max(hi, height);
            }
            return (lo, hi);
        }
    }

    private static BrepInteriorOverlap InspectBoundarySpan(Vector3d normal, InteriorPolygon face, InteriorLineSpan span,
        InteriorPolygon[] own, double epsilon)
    {
        var side = span.Inward.Dot(normal);
        if (side < -epsilon)
            return BrepInteriorOverlap.Overlaps;
        if (side <= epsilon)
            return BrepInteriorOverlap.Undetermined;
        InteriorPolygon? mate = null;
        foreach (var other in own)
            if (other.Face != face.Face && other.Edges.Any(edge => edge.Edge == span.Edge))
            {
                if (mate is not null)
                    return BrepInteriorOverlap.Undetermined;
                mate = other;
            }
        if (mate is null)
            return BrepInteriorOverlap.Undetermined;
        var convex = span.Inward.Dot(mate.Plane.Normal);
        return convex < -epsilon ? BrepInteriorOverlap.Disjoint :
            convex > epsilon ? BrepInteriorOverlap.Overlaps : BrepInteriorOverlap.Undetermined;
    }

    private enum InteriorPoint { Unknown, Outside, Boundary, Inside }

    private readonly record struct InteriorPolygonEdge(BrepEdgeId Edge, Point3d Start, Point3d End,
        Vector2d UvStart, Vector2d UvEnd, bool Synthetic);

    private sealed record InteriorPolygon(BrepFaceId Face, Plane3d Plane, Vector3d U, Vector3d V, Bounds3d Bounds,
        Point3d[][] Loops, InteriorPolygonEdge[] Edges, Bounds3d[] Omissions)
    {
        internal PolygonSegment[] Segments { get; } = Edges.Select(edge => new PolygonSegment(edge.UvStart, edge.UvEnd)).ToArray();

        internal Vector2d Project(Point3d point)
        {
            var offset = point.OffsetFrom(Plane.Origin);
            return new(offset.Dot(U), offset.Dot(V));
        }

        internal Point3d Lift(Vector2d uv) => Plane.Origin.Along(U, uv.X).Along(V, uv.Y);
    }
}
