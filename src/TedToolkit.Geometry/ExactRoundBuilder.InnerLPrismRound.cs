// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar end and rail retention in SolidCore's blend/fillet_executive/session/insertion.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadInnerLPrismRailLimit(Brep body, BrepEdgeRound round, double tolerance,
        CancellationToken cancellationToken, out (BrepFaceId Support, Point3d Midpoint, double ContactRadius) limit)
    {
        limit = default;
        var guide = body.GetEdge(round.Edge);
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (8, 18, 12))
            return false;

        try
        {
            var origin = body.GetVertex(start).Point;
            var tip = body.GetVertex(end).Point;
            var span = tip.OffsetFrom(origin);
            var guideAxis = ReadCardinalAxis(span);
            if (guideAxis < 0 || !span.TryNormalizeDirection(out var axis) ||
                !TryReadTaperFaces(body, tolerance, out var faces) ||
                faces.Any(face => body.GetFace(face.Id) is not
                    { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null }) ||
                faces.Where(face => face.Uses.Any(use => use.Edge == round.Edge)).ToArray() is not [var first, var second] ||
                !TryReadPlanarRoundCap(body, faces, first, second, round.Edge, start, out var near) ||
                !TryReadPlanarRoundCap(body, faces, first, second, round.Edge, end, out var far) || near.Face.Id == far.Face.Id ||
                axis.Dot(near.Face.Inward) < 1 - AngularRoundoff || -axis.Dot(far.Face.Inward) < 1 - AngularRoundoff ||
                ReadOpenRoundSide(first, second, near.FirstEnd, near.SecondEnd, origin) != -1 ||
                ReadOpenRoundSide(first, second, far.FirstEnd, far.SecondEnd, tip) != -1)
                return false;

            var firstAxis = ReadCardinalAxis(near.FirstEnd.OffsetFrom(origin));
            var secondAxis = ReadCardinalAxis(near.SecondEnd.OffsetFrom(origin));
            if (firstAxis < 0 || secondAxis < 0 || firstAxis == secondAxis || firstAxis == guideAxis || secondAxis == guideAxis ||
                far.FirstEnd.OffsetFrom(near.FirstEnd) != span || far.SecondEnd.OffsetFrom(near.SecondEnd) != span ||
                !HasRectangle(first, origin, tip, near.FirstEnd, far.FirstEnd) ||
                !HasRectangle(second, origin, tip, near.SecondEnd, far.SecondEnd))
                return false;

            // Both complete support rectangles are perpendicular. A circular section
            // moves each contact by exactly its radius along the corresponding cap leg.
            var firstReach = ReadWidth(origin, near.FirstEnd, firstAxis);
            var secondReach = ReadWidth(origin, near.SecondEnd, secondAxis);
            var modelZone = Math.Max(tolerance, body.Tolerance);
            foreach (var edge in body.Edges)
                modelZone = Math.Max(modelZone, edge.Tolerance);
            foreach (var vertex in body.Vertices)
                modelZone = Math.Max(modelZone, vertex.Tolerance);
            foreach (var face in body.Faces)
                modelZone = Math.Max(modelZone, face.Tolerance);
            var firstLimits = firstReach.High < secondReach.High || firstReach.High == secondReach.High && first.Id.Index < second.Id.Index;
            var reach = firstLimits ? firstReach : secondReach;
            if (!(((RoundedInterval)round.Radius).TightSubtract(reach).Low > modelZone) ||
                !CanRoundInnerLPrism(body, round.Edge, start, end, faces, near, far, axis, tolerance, cancellationToken) ||
                !body.TryBoundEdgeTrimGap(round.Edge, tolerance, out _, cancellationToken))
                return false;

            var radiusAtContact = firstLimits ? Math.Abs(Coordinate(near.FirstEnd, firstAxis) - Coordinate(origin, firstAxis)) :
                Math.Abs(Coordinate(near.SecondEnd, secondAxis) - Coordinate(origin, secondAxis));
            limit = (firstLimits ? first.Id : second.Id, origin.Midpoint(tip), radiusAtContact);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        static int ReadCardinalAxis(Vector3d step)
        {
            if (!step.IsFinite)
                return -1;
            if (step.X != 0 && step.Y == 0 && step.Z == 0)
                return 0;
            if (step.X == 0 && step.Y != 0 && step.Z == 0)
                return 1;
            return step.X == 0 && step.Y == 0 && step.Z != 0 ? 2 : -1;
        }

        static bool HasRectangle(PlanarTaperFace face, Point3d a, Point3d b, Point3d c, Point3d d) =>
            face.Corners.Length == 4 && face.Corners.Contains(a) && face.Corners.Contains(b) &&
            face.Corners.Contains(c) && face.Corners.Contains(d);

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };

        static RoundedInterval ReadWidth(Point3d start, Point3d end, int axis)
        {
            var a = Coordinate(start, axis);
            var b = Coordinate(end, axis);
            return ((RoundedInterval)Math.Max(a, b)).TightSubtract(Math.Min(a, b));
        }
    }

    private static bool CanRoundInnerLPrism(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        PlanarTaperFace[] faces, PlanarTaperCap first, PlanarTaperCap last, Vector3d axis, double tolerance,
        CancellationToken cancellationToken)
    {
        var guide = body.GetEdge(selected);
        if ((faces.Length, body.Edges.Length, body.Vertices.Length) != (8, 18, 12) ||
            guide is not { CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false, IsNativeBareLine: null } ||
            body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;

        var origin = body.GetVertex(start).Point;
        var tip = body.GetVertex(end).Point;
        var span = tip.OffsetFrom(origin);
        if (!HasSinglePrismReflex(first.Face, origin, tolerance) || !HasSinglePrismReflex(last.Face, tip, tolerance) ||
            !first.Face.Corners.All(corner => last.Face.Corners.Count(other => other.OffsetFrom(corner.Along(span, 1)).Length <= tolerance) == 1) ||
            !last.Face.Corners.All(corner => first.Face.Corners.Count(other => corner.OffsetFrom(other.Along(span, 1)).Length <= tolerance) == 1))
            return false;

        // The two cap cycles bound the same L section. All four-edge side loops must join
        // corresponding cap edges along the guide direction, with no additional supports.
        var near = first.Face.Uses.Select(use => use.Edge).ToHashSet();
        var far = last.Face.Uses.Select(use => use.Edge).ToHashSet();
        if (near.Overlaps(far))
            return false;
        foreach (var face in faces)
        {
            if (face.Id == first.Face.Id || face.Id == last.Face.Id)
                continue;
            if (face.Uses.Length != 4 || Math.Abs(face.Inward.Dot(axis)) > AngularRoundoff ||
                face.Uses.Count(use => near.Contains(use.Edge)) != 1 || face.Uses.Count(use => far.Contains(use.Edge)) != 1)
                return false;
            foreach (var use in face.Uses)
            {
                if (near.Contains(use.Edge) || far.Contains(use.Edge))
                    continue;
                var edge = body.GetEdge(use.Edge);
                if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                    return false;
                var displacement = body.GetVertex(b).Point.OffsetFrom(body.GetVertex(a).Point);
                if (!(Math.Min(displacement.Subtract(span).Length, displacement.Add(span).Length) <= tolerance))
                    return false;
            }
        }

        foreach (var id in InnerLPrismEndEdges(first, last))
        {
            var edge = body.GetEdge(id);
            if (edge.CurveLabel is not null || edge.IsNativeBareLine is true && edge.NativeLineBasis is null ||
                body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                return false;
            _ = ReadInnerLPrismAffineForm(edge.Curve, edge.Interval);
            foreach (var use in body.GetRadialEdgeUses(id))
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id)
                    return false;
                _ = ReadInnerLPrismAffineForm(trim.ParameterCurve, edge.Interval);
            }
            if (!body.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        }
        return true;
    }

    private static bool HasSinglePrismReflex(PlanarTaperFace cap, Point3d corner, double tolerance)
    {
        if (cap.Corners.Length != 6)
            return false;
        Span<int> turns = stackalloc int[6];
        var selected = -1;
        var positives = 0;
        for (var i = 0; i < cap.Corners.Length; i++)
        {
            var current = cap.Corners[i];
            var before = current.OffsetFrom(cap.Corners[(i + 5) % 6]);
            var after = cap.Corners[(i + 1) % 6].OffsetFrom(current);
            if (!(before.Length > 8 * tolerance && after.Length > 8 * tolerance) ||
                !before.TryNormalizeDirection(out var incoming) || !after.TryNormalizeDirection(out var outgoing) ||
                Math.Abs(incoming.Dot(outgoing)) > AngularRoundoff)
                return false;
            var turn = incoming.Cross(outgoing).Dot(cap.Inward);
            if (!(Math.Abs(turn) >= 1 - AngularRoundoff))
                return false;
            turns[i] = Math.Sign(turn);
            if (turn > 0)
                positives++;
            if (current.OffsetFrom(corner).Length <= tolerance)
            {
                if (selected != -1)
                    return false;
                selected = i;
            }
        }
        return selected >= 0 && (positives == 1 && turns[selected] > 0 || positives == 5 && turns[selected] < 0);
    }

    private static BSplineCurve ReadInnerLPrismAffineForm(ICurve3d curve, ParameterInterval clock)
    {
        if (curve is not (LineSegment3d or BSplineCurve or BSplineCurve2d) || curve.DomainStart != clock.Min ||
            curve.DomainEnd != clock.Max || BrepCurveGeometry.ReadExactAffineSpline(curve, clock) is not
                { Degree: 1, ControlPoints: [var first, var last] } form || first == last ||
            !(form.Weights.IsEmpty || form.Weights is [var weight, var equal] && weight == equal && weight > 0))
            throw new ArithmeticException("The L-prism round requires a two-control affine curve on the authored edge clock.");
        return form;
    }

    private static bool TryClipInnerLPrismEdge(BrepEdge edge, BrepVertexId corner, Point3d contact, out BrepEdge kept)
    {
        kept = default;
        var source = ReadInnerLPrismAffineForm(edge.Curve, edge.Interval);
        var first = source.ControlPoints[0];
        var last = source.ControlPoints[^1];
        if (!last.OffsetFrom(first).TryGetLengthAndDirection(out var length, out var direction))
            return false;
        var cut = edge.Interval.Evaluate(contact.OffsetFrom(first).Dot(direction) / length);
        if (!(edge.Interval.Min < cut && cut < edge.Interval.Max))
            return false;
        ParameterInterval clock = edge.StartVertex == corner ? new(cut, edge.Interval.Max) : new(edge.Interval.Min, cut);
        var form = source.Extract(clock);
        if (edge.NativeLineBasis is { } basis)
        {
            // The portable bare-line kind binds the exact fused evaluation of its original basis.
            // Keep that basis while the whole-window check below compares this restricted form to the source.
            var vector = basis.End.OffsetFrom(basis.Start);
            var a = NativePoint(clock.Min);
            var b = NativePoint(clock.Max);
            if (!a.IsFinite || !b.IsFinite || a == b)
                return false;
            form = new(1, [a, b], [clock.Min, clock.Min, clock.Max, clock.Max]);

            Point3d NativePoint(double parameter) => new(Math.FusedMultiplyAdd(parameter, vector.X, basis.Start.X),
                Math.FusedMultiplyAdd(parameter, vector.Y, basis.Start.Y), Math.FusedMultiplyAdd(parameter, vector.Z, basis.Start.Z));
        }
        kept = (edge with { Curve = form, Interval = clock }).WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
        return true;
    }

    private static bool CertifyInnerLPrismRound(Brep source, Brep candidate, BrepEdgeId selected, PlanarTaperCap first,
        PlanarTaperCap last, double tolerance, CancellationToken cancellationToken)
    {
        foreach (var id in InnerLPrismEndEdges(first, last))
        {
            var original = source.GetEdge(id);
            var clipped = candidate.GetEdge(id);
            var clock = clipped.Interval;
            var originalForm = ReadInnerLPrismAffineForm(original.Curve, original.Interval);
            if (clipped.Curve is not BSplineCurve form || !originalForm.TryBoundCorrespondenceGap(clock, form, clock, out var gap,
                    cancellationToken: cancellationToken) ||
                !(gap <= tolerance) || !Certify(id))
                return false;
        }
        if (!Certify(selected))
            return false;
        for (var i = source.Edges.Length; i < candidate.Edges.Length; i++)
            if (!Certify(new(i)))
                return false;
        return true;

        bool Certify(BrepEdgeId id)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = candidate.GetEdge(id);
            return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(candidate.GetVertex(a).Point).Length <= tolerance &&
                edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(candidate.GetVertex(b).Point).Length <= tolerance &&
                candidate.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken);
        }
    }

    private static BrepEdgeId[] InnerLPrismEndEdges(PlanarTaperCap first, PlanarTaperCap last) =>
        [first.FirstEdge, first.SecondEdge, last.FirstEdge, last.SecondEdge];
}
