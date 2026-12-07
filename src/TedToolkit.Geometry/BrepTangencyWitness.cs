// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tangency_point in solidcore/src/intersect/curve_class/witness.rs.

namespace TedToolkit.Geometry;

internal static class BrepTangencyWitness
{
    private static readonly double SineTolerance = Math.Sin(Math.PI / 18000);

    internal static BrepFaceCurveInterval[]? Refine(ICurve3d curve, ProtoFaceTrace face, (Brep Body, BrepFaceId Face) partner,
        ReadOnlySpan<BrepFaceCurveInterval> intervals, double tolerance, CancellationToken cancellationToken)
    {
        List<BrepFaceCurveInterval>? refined = null;
        for (var i = 0; i < (refined?.Count ?? intervals.Length); i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var part = refined is null ? intervals[i] : refined[i];
            if (part.Midpoint.Classification.Edge is not { } edge)
                continue;
            var atStart = part.Start.Classification.Vertex.HasValue;
            var atEnd = part.End.Classification.Vertex.HasValue;
            if (atStart == atEnd)
                continue;

            var boundary = atStart ? part.End : part.Start;
            var adjacent = atStart ? i + 1 : i - 1;
            if ((uint)adjacent >= (uint)(refined?.Count ?? intervals.Length) || boundary.Classification.Edge != edge ||
                face.Trace.ParameterCurve.HasPointQueryBreak(boundary.Parameter))
                continue;

            var neighbor = refined is null ? intervals[adjacent] : refined[adjacent];
            var shared = atStart ? neighbor.Start : neighbor.End;
            var side = neighbor.Midpoint.Classification;
            // The adjoining interval supplies the material side of the cut away from the vertex.
            if (shared.Parameter != boundary.Parameter || shared.Classification.Edge != edge ||
                side.Location is not (BrepFacePointLocation.Interior or BrepFacePointLocation.Outside) ||
                FindVertex(curve, (face.Body, face.Face), partner, part, tolerance, cancellationToken) is null)
                continue;

            var start = atStart ? part.Start : neighbor.Start;
            var end = atStart ? neighbor.End : part.End;
            var middle = double.Lerp(start.Parameter, end.Parameter, .5);
            var station = new BrepFaceCurveStation(middle, SplineKnotSide.Right, face.Trace.EvaluateUv(middle), side);
            refined ??= new(intervals.ToArray());
            i = Math.Min(i, adjacent);
            refined[i] = new(start, station, end);
            refined.RemoveAt(i + 1);
        }
        return refined?.ToArray();
    }

    internal static BrepFaceCurveStation? FindVertex(ICurve3d curve, (Brep Body, BrepFaceId Face) face,
        (Brep Body, BrepFaceId Face) partner, BrepFaceCurveInterval interval, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (interval.Midpoint.Classification.Edge is not { } id ||
            (ReferenceEquals(face.Body, partner.Body) && face.Face == partner.Face))
            return null;

        try
        {
            var edge = face.Body.GetEdge(id);
            if (ReferenceEquals(curve, edge.Curve) || ReadEdgeCarrier(edge, tolerance) is not { } carrier)
                return null;

            var uses = face.Body.GetRadialEdgeUses(id);
            var occurrences = 0;
            foreach (var use in uses)
                if (use.Face == face.Face)
                    occurrences++;
            if (occurrences != 1 || uses.Length < 2)
                return null;

            var a = curve.EvaluateJet(interval.Start.Parameter, interval.Start.Side);
            var b = curve.EvaluateJet(interval.End.Parameter, interval.End.Side);
            var m = curve.Evaluate(interval.Midpoint.Parameter, interval.Midpoint.Side);
            if (face.Body.ClosestPointOnEdge(id, a.Position, 0) is not { EdgeParameter: { } ta } footA ||
                face.Body.ClosestPointOnEdge(id, b.Position, 0) is not { EdgeParameter: { } tb } footB || ta == tb ||
                face.Body.ClosestPointOnEdge(id, m, 0) is not { EdgeParameter: { } tm } footM ||
                !(Math.Min(ta, tb) < tm && tm < Math.Max(ta, tb)))
                return null;

            var gapTolerance = tolerance + edge.Tolerance;
            var zero = Line3d.EffectiveZero * (1 + Math.Max(a.Position.MaximumMagnitude, b.Position.MaximumMagnitude));
            if (!(Math.Max(footA.Distance, Math.Max(footM.Distance, footB.Distance)) <= gapTolerance) ||
                !Approaches(a, b, footA, footB, footM.Distance, zero))
                return null;

            var first = ReadVertex(face.Body, edge, a.Position, footA.Point, interval.Start, out var ambiguousStart);
            var last = ReadVertex(face.Body, edge, b.Position, footB.Point, interval.End, out var ambiguousEnd);
            if (ambiguousStart || ambiguousEnd || (first is null) == (last is null))
                return null;
            var contact = first ?? last!.Value;
            if (contact.Station.Classification.Vertex != contact.Vertex)
                return null;

            var middle = edge.Curve.Evaluate(double.Lerp(ta, tb, .5));
            var partnerFace = partner.Body.GetFace(partner.Face);
            foreach (var use in uses)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (use.Face == face.Face)
                    continue;
                if (ReferenceEquals(partner.Body, face.Body) && use.Face == partner.Face)
                    return null;
                var neighbor = face.Body.GetFace(use.Face);
                if (ReadIntersections(partnerFace, neighbor) is not { Length: > 0 } intersections)
                    return null;
                var reach = Math.Max(tolerance, edge.Tolerance + neighbor.Tolerance);
                var points = AnalyticTangencyWitness.FindStretchContacts(carrier, intersections, footA.Point, middle,
                    footB.Point, reach, SineTolerance);
                if (points is not { Length: > 0 } || Array.Exists(points, point =>
                        !(point.OffsetFrom(contact.Value.Point).Length <= Math.Max(contact.Value.Tolerance, zero))))
                    return null;
            }
            return contact.Station;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool Approaches(CurveDerivatives3d a, CurveDerivatives3d b, BrepClosestPoint footA, BrepClosestPoint footB,
        double middleDistance, double zero)
    {
        var separationA = Across(footA.Point.OffsetFrom(a.Position), a.FirstDerivative);
        var separationB = Across(footB.Point.OffsetFrom(b.Position), b.FirstDerivative);
        return Math.Max(footA.Distance, Math.Max(footB.Distance, middleDistance)) > zero &&
            !(separationA.Length > zero && separationB.Length > zero && separationA.Dot(separationB) < 0);

        static Vector3d Across(Vector3d separation, Vector3d tangent) =>
            tangent.TryGetLengthAndDirection(out var length, out var unit) && length > Line3d.EffectiveZero
                ? separation.Subtract(unit.Scale(separation.Dot(unit))) : separation;
    }

    private static (BrepVertexId Vertex, BrepVertex Value, BrepFaceCurveStation Station)? ReadVertex(Brep body, BrepEdge edge,
        Point3d source, Point3d foot, BrepFaceCurveStation station, out bool ambiguous)
    {
        var first = Read(edge.StartVertex);
        var last = edge.EndVertex != edge.StartVertex ? Read(edge.EndVertex) : null;
        ambiguous = first is not null && last is not null;
        return ambiguous ? null : first ?? last;

        (BrepVertexId Vertex, BrepVertex Value, BrepFaceCurveStation Station)? Read(BrepVertexId? vertex)
        {
            if (vertex is not { } id)
                return null;
            var value = body.GetVertex(id);
            var reach = Math.Max(value.Tolerance, Line3d.EffectiveZero * (1 + value.Point.MaximumMagnitude));
            return source.OffsetFrom(value.Point).Length <= reach && foot.OffsetFrom(value.Point).Length <= reach
                ? (id, value, station) : null;
        }
    }

    private static TangencyCarrier? ReadEdgeCarrier(BrepEdge edge, double tolerance)
    {
        if (TangencyCarrier.Read(edge.Curve) is { } carrier)
            return carrier;
        if (edge.Curve is not BSplineCurve { Degree: 2 } spline)
            return null;
        var circle = edge.CurveLabel switch
        {
            Circle3d label => label,
            CircularArc3d label => label.Circle,
            _ => spline.TryReadOffsetCircle(tolerance / 64, out var support, out _) ? support : (Circle3d?)null,
        };
        return circle is { } candidate && ConicSectionForm.FromSpline(candidate, spline) is not null
            ? TangencyCarrier.Read(candidate) : null;
    }

    private static TangencyCarrier[]? ReadIntersections(BrepFace first, BrepFace second)
    {
        var a = ReadPlane(first);
        var b = ReadPlane(second);
        if (a is { } planeA && b is { } planeB)
            return planeA.TryIntersect(planeB, out var line, out _) ? ReadSingle(line) : null;
        if (a is { } left)
            return IntersectPlaneSupport(left, second);
        if (b is { } right)
            return IntersectPlaneSupport(right, first);
        if (ReadCylinder(first) is not { } ca || ReadCylinder(second) is not { } cb ||
            ca.Frame.ZAxis.Cross(cb.Frame.ZAxis) != default)
            return null;

        Span<Point3d> points = stackalloc Point3d[2];
        var circle = new Circle3d(ca.Frame, ca.Radius);
        if (!circle.TryIntersectProjectedCircle(new(cb.Frame, cb.Radius), points, out var count, out var same) || same)
            return null;
        return ReadGenerators(ca.Frame.ZAxis, points[..count]);
    }

    private static TangencyCarrier[]? IntersectPlaneSupport(Plane3d plane, BrepFace face)
    {
        if (ReadCylinder(face) is { } cylinder)
        {
            var axis = cylinder.Frame.ZAxis;
            if (axis.Cross(plane.Normal) == default)
            {
                var height = plane.Origin.OffsetFrom(cylinder.Frame.Origin).Dot(axis);
                var frame = cylinder.Frame.Translate(axis.Scale(height));
                return ReadSingle(new Circle3d(frame, cylinder.Radius));
            }
            if (axis.Dot(plane.Normal) != 0)
                return null;
            Span<Point3d> points = stackalloc Point3d[2];
            var circle = new Circle3d(cylinder.Frame, cylinder.Radius);
            return circle.TryIntersectPlane(plane, points, out var count, out var same) && !same
                ? ReadGenerators(axis, points[..count]) : null;
        }
        if (face.SurfaceLabel is not SphereFaceLabel sphere ||
            !face.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
            return null;
        var distance = plane.Origin.OffsetFrom(sphere.Frame.Origin).Dot(plane.Normal);
        Vector3d reference = Math.Abs(plane.Normal.X) < .75 ? new(1, 0, 0) : new(0, 1, 0);
        if (!(Math.Abs(distance) < sphere.Radius) || !Frame3d.TryCreateFromStep(
                sphere.Frame.Origin.Along(plane.Normal, distance), plane.Normal, reference, out var circleFrame))
            return null;
        var radius = CircularLineIntersection.HalfChordLength(sphere.Radius, Math.Abs(distance));
        return ReadSingle(new Circle3d(circleFrame, radius));
    }

    private static TangencyCarrier[]? ReadSingle(ICurve3d curve) =>
        TangencyCarrier.Read(curve) is { } carrier ? [carrier] : null;

    private static TangencyCarrier[]? ReadGenerators(Vector3d axis, ReadOnlySpan<Point3d> points)
    {
        var carriers = new TangencyCarrier[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (TangencyCarrier.Read(new Line3d(points[i], axis)) is not { } carrier)
                return null;
            carriers[i] = carrier;
        }
        return carriers;
    }

    private static Plane3d? ReadPlane(BrepFace face)
    {
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        return plane is not null && plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal)
            ? new(plane.Origin, normal) : null;
    }

    private static CylinderFaceLabel? ReadCylinder(BrepFace face) => face.SurfaceLabel is CylinderFaceLabel cylinder &&
        face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ? cylinder : null;
}
