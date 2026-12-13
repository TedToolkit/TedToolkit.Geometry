// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the intersecting supports in SolidCore's blend/feature_executive/annular.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record IntersectingGrooveJoin(Point3d Center, double Radius, ISurface3d Lower, ISurface3d Upper,
        BrepRingGrooveReach? RequiredReach);

    private readonly record struct GrooveGenerator(ISurface3d Surface, RoundedInterval Slope);

    private sealed record IntersectingGroovePart(Brep Body, Dictionary<BrepEdgeId, BrepEdgeId> CompactEdges);

    private IntersectingGrooveJoin? ReadIntersectingGrooveJoin(GrooveSupport lower, GrooveSupport upper, Vector3d axis, double proof)
    {
        if (ReadGrooveGenerator(lower, lower.Far, lower.Contact, axis, proof) is not { } low ||
            ReadGrooveGenerator(upper, upper.Contact, upper.Far, axis, proof) is not { } high)
            return null;
        var lowRadius = (RoundedInterval)lower.Contact.Circle.Radius;
        var highRadius = (RoundedInterval)upper.Contact.Circle.Radius;
        var gap = GrooveHeightBounds(upper.Contact, lower.Contact, axis);
        var denominator = low.Slope.TightSubtract(high.Slope);
        if (!denominator.IsFinite || denominator.Low <= 0 && denominator.High >= 0)
            return null;
        var station = highRadius.TightSubtract(lowRadius).TightSubtract(high.Slope.TightMultiply(gap)).TightDivide(denominator);
        var radius = lowRadius.TightAdd(low.Slope.TightMultiply(station));
        if (!station.IsFinite || !radius.IsFinite || station.Low <= proof || gap.TightSubtract(station).Low <= proof ||
            radius.Low <= proof || station.High - station.Low > proof || radius.High - radius.Low > proof)
            return null;

        var lowerReach = SlantUpperBound(station, low.Slope);
        var upperReach = SlantUpperBound(gap.TightSubtract(station), high.Slope);
        BrepRingGrooveReach? required = double.IsFinite(lowerReach) && double.IsFinite(upperReach)
            ? new(lowerReach, upperReach)
            : null;
        return new(lower.Contact.Circle.Center.Along(axis, double.Lerp(station.Low, station.High, .5)),
            double.Lerp(radius.Low, radius.High, .5), low.Surface, high.Surface, required);

        static double SlantUpperBound(RoundedInterval axial, RoundedInterval slope)
        {
            if (slope == default)
                return axial.High;
            var scale = BlendJoinGap.Root(((RoundedInterval)1).TightAdd(slope.Square()));
            return axial.TightMultiply(scale).High;
        }
    }

    private GrooveGenerator? ReadGrooveGenerator(GrooveSupport support, GrooveRing from, GrooveRing to, Vector3d axis, double proof)
    {
        var length = GrooveHeightBounds(to, from, axis);
        var radiusChange = ((RoundedInterval)to.Circle.Radius).TightSubtract(from.Circle.Radius);
        if (!length.IsFinite || length.Low <= proof || Math.Min(from.Circle.Radius, to.Circle.Radius) <= proof ||
            !Frame3d.TryCreateFromStep(from.Circle.Center, axis, from.Circle.Frame.XAxis, out var frame))
            return null;
        var conical = radiusChange.Magnitude > proof;
        var slope = conical ? radiusChange.TightDivide(length) : default;
        var angle = Math.Atan(double.Lerp(slope.Low, slope.High, .5));
        if (conical && !(Math.Abs(angle) is >= 1e-12 and < Math.PI / 2))
            return null;
        ISurface3d surface = conical ? new ConeSurface3d(frame, from.Circle.Radius, angle) : new CylinderSurface3d(frame, from.Circle.Radius);
        return IsGrooveBand(support.Band, from, to, axis, proof, conical) && support.Band.Surface.LiesOnAnalyticSupport(surface)
            ? new(surface, slope)
            : null;
    }

    private static RoundedInterval GrooveHeightBounds(GrooveRing to, GrooveRing from, Vector3d axis) =>
        (new RoundedVector3d(to.Circle.Center) - new RoundedVector3d(from.Circle.Center)).Dot(new RoundedVector3d(axis));

    private static bool ClearsIntersectingGrooveRim(IntersectingGrooveJoin join, Circle3d rim, double proof) =>
        ClearsSupport(join.Lower, rim, proof) && ClearsSupport(join.Upper, rim, proof);

    private static bool ClearsSupport(ISurface3d support, Circle3d rim, double proof)
    {
        if (support is ConeSurface3d cone)
            return ClearsTaperedGrooveRim(cone, rim, proof);
        var cylinder = (CylinderSurface3d)support;
        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        var offset = new RoundedVector3d(rim.Center) - new RoundedVector3d(cylinder.Frame.Origin);
        var radialOffset = (offset - axis * offset.Dot(axis)).ScaledLength();
        var clearance = ((RoundedInterval)cylinder.Radius).TightSubtract(((RoundedInterval)rim.Radius).TightAdd(radialOffset));
        return clearance.IsFinite && clearance.Low > proof;
    }

    private RingGrooveRemoval? CloseIntersectingGroove(HashSet<BrepFaceId> selected, GrooveSupport lower, GrooveSupport upper,
        IntersectingGrooveJoin join, Vector3d axis, double proof, bool includeExtractedFeature, CancellationToken cancellationToken)
    {
        var lowerRow = TransportRingGrooveRim(lower, join, axis);
        var upperRow = TransportRingGrooveRim(upper, join, axis);
        var sharedUpperRow = lowerRow.Reparameterize(upper.Band.Surface.ActiveSurfaceBounds.U);
        if (!SameRingGrooveBasis(upperRow, sharedUpperRow))
            return null;
        for (var i = 0; i < upperRow.ControlPoints.Length; i++)
            if (!CurveGapQueries.TryBoundPointDistance(upperRow.ControlPoints[i], sharedUpperRow.ControlPoints[i], out var gap) || gap > proof)
                return null;

        var restored = AssembleIntersectingGroovePart(selected, lower, upper, join, lowerRow, sharedUpperRow,
            axis, proof, shortPatch: false, cancellationToken);
        if (restored is null)
            return null;
        var faceSources = Enumerable.Range(0, _faces.Length).Where(index => !selected.Contains(new(index)))
            .Select(index => new[] { index }).ToArray();
        var edgeSources = restored.CompactEdges.OrderBy(pair => pair.Value.Index)
            .Select(pair => pair.Key.Index < _edges.Length ? new[] { pair.Key.Index } : Array.Empty<int>()).ToArray();
        if (!includeExtractedFeature)
            return new(restored.Body, faceSources, edgeSources);
        var extracted = AssembleIntersectingGroovePart(selected, lower, upper, join, lowerRow, sharedUpperRow,
            axis, proof, shortPatch: true, cancellationToken);
        return extracted is null ? null : new(restored.Body, faceSources, edgeSources) { Extracted = extracted.Body };
    }

    private static BSplineCurve TransportRingGrooveRim(GrooveSupport support, IntersectingGrooveJoin join, Vector3d axis)
    {
        var chart = support.Band.Surface;
        var curve = chart.CreateIsoCurveAtV(chart.ActiveSurfaceBounds.V.Evaluate(support.Band.ContactRow));
        var rim = support.Contact.Circle;
        var points = curve.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
        {
            var offset = points[i].OffsetFrom(rim.Center);
            var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
            points[i] = join.Center.Along(radial, join.Radius / rim.Radius);
        }
        return new(curve.Degree, points, curve.Knots, curve.Weights);
    }

    private static bool SameRingGrooveBasis(BSplineCurve first, BSplineCurve second) =>
        first.Degree == second.Degree && first.Knots.SequenceEqual(second.Knots) && first.Weights.SequenceEqual(second.Weights);

    private IntersectingGroovePart? AssembleIntersectingGroovePart(HashSet<BrepFaceId> selected,
        GrooveSupport lower, GrooveSupport upper, IntersectingGrooveJoin join, BSplineCurve lowerRow, BSplineCurve upperRow,
        Vector3d axis, double proof, bool shortPatch, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var lowRim = shortPatch ? lower.Band.Top : lower.Band.Bottom;
        var highRim = shortPatch ? upper.Band.Bottom : upper.Band.Top;
        if (CreateIntersectingGrooveBand(lower, lowRim, lowerRow, join.Lower, join.Center, axis, proof, isLower: true) is not { } low ||
            CreateIntersectingGrooveBand(upper, highRim, upperRow, join.Upper, join.Center, axis, proof, isLower: false) is not { } high)
            return null;

        var start = GetEdge(lowRim.Edge).StartVertex!.Value;
        var finish = GetEdge(highRim.Edge).StartVertex!.Value;
        var joinPoint = lowerRow.ControlPoints[0];
        var joinVertex = new BrepVertexId(_vertices.Length);
        var joinEdge = new BrepEdgeId(_edges.Length);
        var lowSeam = new BrepEdgeId(_edges.Length + 1);
        var highSeam = new BrepEdgeId(_edges.Length + 2);
        var clock = new ParameterInterval(0, 1);
        BrepVertex[] vertices = [.. _vertices, new(joinPoint)];
        BrepEdge[] edges =
        [
            .. _edges,
            new(lowerRow, new(lowerRow.DomainStart, lowerRow.DomainEnd), joinVertex, joinVertex),
            new(new LineSegment3d(GetVertex(start).Point, joinPoint), clock, start, joinVertex),
            new(new LineSegment3d(joinPoint, GetVertex(finish).Point), clock, joinVertex, finish),
        ];
        // The staged edge supplies one intrinsic join clock to both new pcurves.
        var carriers = new Brep(vertices, edges, _loops, _faces, _shells, _regions, Tolerance);
        PeriodicBandRim joinRim = new(joinEdge, true);
        BrepLoop[] loops =
        [
            .. _loops,
            new(carriers.CreatePeriodicBandTrims(low, false, lowRim, joinRim, lowSeam, clock)),
            new(carriers.CreatePeriodicBandTrims(high, false, joinRim, highRim, highSeam, clock)),
        ];
        Brep boundary;
        Dictionary<BrepEdgeId, BrepEdgeId> map;
        if (shortPatch)
        {
            var lowId = new BrepFaceId(_faces.Length);
            var highId = new BrepFaceId(_faces.Length + 1);
            var lowSide = ReadOutwardFaceUse(lower.Face).IsReversed;
            var highSide = ReadOutwardFaceUse(upper.Face).IsReversed;
            var outside = selected.OrderBy(id => id.Index).Select(id =>
            {
                var side = ReadOutwardFaceUse(id);
                return side with { IsReversed = !side.IsReversed };
            });
            BrepFace[] faces = [.. _faces, new(low, [new(_loops.Length)], lowSide), new(high, [new(_loops.Length + 1)], highSide)];
            var staged = new Brep(vertices, edges, loops, faces,
                [new(new(0), [.. outside, new(lowId, lowSide), new(highId, highSide)])], [new(true, [new(0)])], Tolerance);
            var keep = Enumerable.Range(0, faces.Length).Select(i => i >= _faces.Length || selected.Contains(new(i))).ToArray();
            boundary = BrepStitcher.KeepFaces(staged, keep, out map, out _, keepWires: false);
            boundary = BrepStitcher.AssembleSelectedBoundary(boundary, cancellationToken);
        }
        else
        {
            var faces = (BrepFace[])_faces.Clone();
            faces[lower.Face.Index] = ExtendFace(lower.Face, low, _loops.Length);
            faces[upper.Face.Index] = ExtendFace(upper.Face, high, _loops.Length + 1);
            var staged = new Brep(vertices, edges, loops, faces, _shells, _regions, Tolerance);
            var keep = Enumerable.Range(0, faces.Length).Select(i => !selected.Contains(new(i))).ToArray();
            boundary = BrepStitcher.KeepFaces(staged, keep, out map, out _);
        }

        if ((boundary.Faces.Length, boundary.Edges.Length, boundary.Vertices.Length) != (shortPatch ? (5, 8, 5) : (4, 5, 3)))
            return null;
        foreach (var edge in new[] { lowRim.Edge, highRim.Edge, joinEdge, lowSeam, highSeam })
        {
            var zone = edges[edge.Index].Tolerance;
            var budget = zone > 0 ? Math.Min(zone, proof) : proof;
            if (!map.TryGetValue(edge, out var compacted) ||
                !boundary.TryBoundEdgeTrimGap(compacted, budget, out _, cancellationToken))
                return null;
        }
        return boundary.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            boundary.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? new(boundary, map) : null;

        BrepFace ExtendFace(BrepFaceId id, BSplineSurface surface, int loop)
        {
            var face = GetFace(id);
            return new BrepFace(surface, [new(loop)], face.FirstSideIsReversed).WithTolerance(face.Tolerance);
        }
    }

    private static BSplineSurface? CreateIntersectingGrooveBand(GrooveSupport side, PeriodicBandRim rim, BSplineCurve join,
        ISurface3d analytic, Point3d joinCenter, Vector3d axis, double proof, bool isLower)
    {
        var form = side.Band.Surface;
        var domain = form.ActiveSurfaceBounds;
        var atContact = rim.Edge == side.Contact.Edge;
        var rimV = domain.V.Evaluate(atContact ? side.Band.ContactRow : 1 - side.Band.ContactRow);
        var oldHeight = Math.Abs(Height(side.Far, side.Contact, axis));
        var heightFromContact = joinCenter.OffsetFrom(side.Contact.Circle.Center).Dot(axis);
        var joinV = domain.V.Evaluate(side.Band.ContactRow) + heightFromContact / oldHeight * domain.V.Length;
        if (!(oldHeight > proof && double.IsFinite(joinV) && (isLower ? joinV > rimV : joinV < rimV)))
            return null;
        var radial = form.CreateIsoCurveAtV(rimV);
        var (bottom, top) = isLower ? (radial, join) : (join, radial);
        if (!SameRingGrooveBasis(bottom, top) || !MatchIntersectingGrooveRulings(analytic, bottom, top, axis, proof))
            return null;

        var v = isLower ? new ParameterInterval(rimV, joinV) : new ParameterInterval(joinV, rimV);
        var band = BSplineSurface.CreateRuledBand(bottom, top).SwapUV().Reparameterize(new(domain.U, v));
        return band.LiesOnAnalyticSupport(analytic) ? band : null;
    }

    private static bool MatchIntersectingGrooveRulings(ISurface3d analytic, BSplineCurve bottom, BSplineCurve top, Vector3d axis,
        double proof)
    {
        if (analytic is ConeSurface3d cone)
            return MatchTaperedGrooveRulings(cone, bottom, top, proof);
        var height = top.ControlPoints[0].OffsetFrom(bottom.ControlPoints[0]).Dot(axis);
        if (!(height > proof))
            return false;
        for (var i = 0; i < bottom.ControlPoints.Length; i++)
            if (!CurveGapQueries.TryBoundPointDistance(bottom.ControlPoints[i].Along(axis, height), top.ControlPoints[i], out var gap) ||
                gap > proof)
                return false;
        return true;
    }
}
