// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the untrimmed branch of primitive/primitive_creation/p2/planar_path.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record NativeUntrimmedRingJoint(BSplineCurve LongEdge, BSplineCurve ShortEdge,
        BSplineCurve IncomingMiddle, ParameterInterval OutgoingMiddle, double IncomingCut, double OutgoingCut,
        Point3d Seam, Point3d Split, double SeamImprintZone);

    private readonly record struct NativeUntrimmedRingZones(double Original, double LongRim, double ShortRim,
        double IncomingRail, double OutgoingRail, double SeamVertex, double SplitVertex);

    private static Brep? TryBuildNativeUntrimmedRing(SweepProfile profile, BSplineCurve localSection,
        Vector3d pathNormal, PathSweepSpan incoming, PathSweepSpan outgoing, Point3d junction)
    {
        // The native fork obtains the merge scale from the separately swept bodies.
        const double zone = Brep.DefaultTolerance;
        const double mergeTolerance = zone / 2;
        var first = Place(incoming.Start, incoming.Entering);
        var afterIncoming = Place(junction, incoming.Entering);
        var beforeOutgoing = Place(junction, outgoing.Entering);
        var last = Place(outgoing.End, outgoing.Leaving);
        var joint = ReadNativeUntrimmedRingJoint(afterIncoming, beforeOutgoing, outgoing.Entering,
            zone, zone, mergeTolerance);
        if (joint is null)
            return null;

        // The native stitch first compares the two free middle edges at five stations.
        var incomingMiddle = joint.IncomingMiddle;
        var incomingRange = new ParameterInterval(incomingMiddle.DomainStart, incomingMiddle.DomainEnd);
        var outgoingRange = joint.OutgoingMiddle;
        var gap = 0d;
        var search = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
        for (var i = 0; i < 5; i++)
        {
            var t = outgoingRange.Min + outgoingRange.Length * i / 4;
            var feet = afterIncoming.SolvePointInSpans(beforeOutgoing.Evaluate(t), search, incomingRange);
            if (feet.Length == 0)
                return null;
            gap = Math.Max(gap, feet[0].Distance);
        }
        if (gap > 2 * zone)
            return null;
        var radius = Math.Max(gap + zone, 2 * gap);

        // DropCurveBase measures the outgoing boundary trace before the attached trim
        // takes the projected vertex. Its final gap checks use twenty matching stations.
        var outgoingWall = CreateMiterBand(beforeOutgoing, last, outgoing.Entering);
        var chartStart = new Point2d(outgoingWall.DomainU.Start, outgoingRange.Min);
        var chartEnd = new Point2d(outgoingWall.DomainU.Start, outgoingRange.Max);
        var trace = new CurveOnSurface(outgoingWall, UvLine(chartStart, chartEnd));
        var gaps = trace.EstimateMaximumDeviationTo(incomingMiddle, incomingRange, incomingRange,
            new(SampleCount: 20, DistanceTolerance: radius));
        var deviation = gaps.LateralWitness.LateralDeviation;
        var normal = gaps.NormalWitness.SignedNormalDistance;
        if (!(Math.Abs(normal) <= radius && deviation <= radius) ||
            !outgoingWall.TryDropPointFromSeed(joint.Split, chartEnd, out var tail, distanceTolerance: mergeTolerance))
            return null;

        // SetUVTrimCurve retains the reported distance in the interval covered by
        // trim_raise_distance. This branch carries that proof on the transferred trim.
        var reported = double.Hypot(normal, deviation);
        var newTrim = UvLine(chartStart, tail.Parameters);
        if (radius < 2 * reported)
        {
            if (!incomingMiddle.TryBoundLiftGap(newTrim, outgoingWall, out var lift,
                    incomingRange, .001 * zone, .5 * radius) || !(reported <= lift && lift <= 2 * reported))
                return null;
            radius = 2 * reported;
        }

        var incomingSeam = afterIncoming.Evaluate(afterIncoming.DomainStart);
        var outgoingSeam = beforeOutgoing.Evaluate(beforeOutgoing.DomainStart);
        var seamReach = Math.Max(joint.Seam.OffsetFrom(incomingSeam).Length, joint.Seam.OffsetFrom(outgoingSeam).Length);
        var outgoingRailZone = Math.Max(zone, incomingSeam.OffsetFrom(outgoingSeam).Length - mergeTolerance);
        var zones = new NativeUntrimmedRingZones(zone, radius, joint.SeamImprintZone, joint.SeamImprintZone,
            outgoingRailZone, Math.Max(joint.SeamImprintZone, 2 * seamReach), radius);
        return BuildNativeUntrimmedRing(profile, pathNormal, incoming, outgoing, first, afterIncoming,
            beforeOutgoing, last, joint, zones);

        BSplineCurve UvLine(Point2d start, Point2d end) => BSplineCurve.FromControlNet(1,
            [new(start.X, start.Y, 0), new(end.X, end.Y, 0)],
            [incomingRange.Min, incomingRange.Min, incomingRange.Max, incomingRange.Max]);

        BSplineCurve Place(Point3d origin, Vector3d direction)
        {
            var frame = PathFrame(origin, direction, pathNormal);
            return MapProfile(localSection, frame.ToWorld);
        }
    }

    /// <summary>Prepares the retained geometry of the two joined wall rims.</summary>
    /// <remarks>The incoming and outgoing inputs are the independently placed original rims.
    /// The crossing at the lower end starts the natural-boundary range re-drop. Its coincident
    /// leaf ends register the two clocks that keep the lower vertex through native cleanup.</remarks>
    private static NativeUntrimmedRingJoint? ReadNativeUntrimmedRingJoint(BSplineCurve incoming, BSplineCurve outgoing,
        Vector3d outgoingRailDirection, double incomingZone, double outgoingZone, double mergeTolerance)
    {
        const double jointZero = 1e-12;
        var incomingDomain = new ParameterInterval(incoming.DomainStart, incoming.DomainEnd);
        var outgoingDomain = new ParameterInterval(outgoing.DomainStart, outgoing.DomainEnd);
        var exact = jointZero * (1 + incoming.Evaluate(incoming.DomainStart).MaximumMagnitude);
        if (!incoming.TryReadOffsetCircle(exact, out _, out var incomingSweep) || incomingSweep != Math.Tau ||
            !outgoing.TryReadOffsetCircle(exact, out _, out var outgoingSweep) || outgoingSweep != Math.Tau)
            return null;

        // The neighboring native walls only provide two non-grazing, bounded section roots.
        // This solve supplies those roots before the native range re-drop, which has its own tolerance.
        var intersections = incoming.IntersectCurve(outgoing, exact);
        if (intersections.Points is not [var first, var second] || intersections.CurvedOverlaps.Length != 0 ||
            !(outgoingDomain.Min < first.SecondParameter && first.SecondParameter < second.SecondParameter &&
              second.SecondParameter < outgoingDomain.Max))
            return null;

        var incomingTail = new ParameterInterval(second.FirstParameter, incomingDomain.Max);
        var outgoingTail = new ParameterInterval(second.SecondParameter, outgoingDomain.Max);
        var outgoingStart = new SplineCurveIntersection(second.SecondParameter, second.FirstParameter,
            second.SecondSide, second.FirstSide, second.SecondPoint, second.FirstPoint, second.Distance, second.Contact);
        if (!incoming.TryReadNativeBoundaryContact(outgoing, incomingTail, outgoingDomain, mergeTolerance,
                second, out var incomingRun) ||
            !outgoing.TryReadNativeBoundaryContact(incoming, outgoingTail, incomingDomain, mergeTolerance,
                outgoingStart, out var outgoingRun))
            return null;

        // surface_intersector/p3.rs::add_boundary_curve selects the second of two traces
        // on the incoming maximum-side rim. The other edge is split by its own projected foot.
        var incomingCut = incomingRun.SourceEnd;
        var outgoingCut = incomingRun.TargetEnd;
        if (Math.Abs(incomingCut - outgoingRun.SourceEnd) > jointZero * (1 + Math.Abs(incomingCut)) ||
            Math.Abs(incomingCut - outgoingCut) <= jointZero * (1 + Math.Max(Math.Abs(incomingCut), Math.Abs(outgoingCut))))
            return null;

        var firstSpan = outgoing.Extract(new(outgoingDomain.Min, first.SecondParameter));
        var middleSpan = incoming.Extract(new(first.FirstParameter, incomingCut));
        // The compatible upper clocks let native cleanup retain the longer incoming middle
        // and join it to the outgoing head. The lower clocks fail that same check.
        if (Math.Abs(firstSpan.DomainEnd - middleSpan.DomainStart) > jointZero * (1 + Math.Abs(firstSpan.DomainEnd)))
            return null;
        var joined = firstSpan.JoinWith(middleSpan, CurveEnd.End, CurveEnd.Start, mergeTolerance);
        if (joined is null)
            return null;

        var incomingSeam = incoming.Evaluate(incomingDomain.Min);
        var outgoingSeam = outgoing.Evaluate(outgoingDomain.Min);
        var displacement = incomingSeam.OffsetFrom(outgoingSeam);
        var gap = displacement.Length;
        if (!(gap > mergeTolerance && gap <= incomingZone + outgoingZone) || incomingZone != outgoingZone ||
            !outgoingRailDirection.TryNormalizeDirection(out var seamTangent))
            return null;

        // proto_topology/p1/proto.rs::resolve_vertex_definition limits the outgoing-head
        // position to the incoming vertex zone, then projects onto the outgoing seam line.
        var minimum = 1 - incomingZone / gap;
        var maximum = outgoingZone / gap;
        var fraction = minimum <= maximum ? Math.Clamp(0, minimum, maximum) : 0;
        var resolved = outgoingSeam.Along(displacement, fraction);
        resolved = outgoingSeam.Along(seamTangent, resolved.OffsetFrom(outgoingSeam).Dot(seamTangent));
        // point_class.rs::merge_vertex_neighborhood covers the resolved position and the
        // original outgoing seam vertex with their equal source zones.
        var seam = outgoingSeam.Midpoint(resolved);
        var seamImprintZone = outgoingZone + .5 * resolved.OffsetFrom(outgoingSeam).Length;
        var split = incoming.Evaluate(incomingCut).Midpoint(outgoing.Evaluate(outgoingCut));
        return new(joined, outgoing.Extract(new(outgoingCut, outgoingDomain.Max)), middleSpan,
            new(first.SecondParameter, outgoingCut), incomingCut, outgoingCut, seam, split, seamImprintZone);
    }

    /// <summary>Adds a wall with the independently parameterized joint-rim trims.</summary>
    /// <remarks>Both traces keep the original wall charts. The trim intervals use the published
    /// edge parameters so the result can pass the ordinary full edge-trim checks.</remarks>
    private static void AddNativeUntrimmedRingWall(SolidBoundary boundary, BSplineSurface wall,
        BrepEdgeId rail, BrepEdgeId cap, BrepEdgeId longRim, BrepEdgeId shortRim,
        double cut, bool endsAtJoint, ICurve3d? fittedLongTrim = null)
    {
        var (u0, u1) = wall.DomainU;
        var (v0, v1) = wall.DomainV;
        var firstRail = Trim(rail, true, new(u0, v0, 0), new(u0, v1, 0));
        var lastRail = Trim(rail, false, new(u1, v0, 0), new(u1, v1, 0));
        var atJoint = endsAtJoint ? v1 : v0;
        var longTrim = fittedLongTrim is null
            ? Trim(longRim, endsAtJoint, new(u0, atJoint, 0), new(boundary.GetEdge(longRim).Interval.Max, atJoint, 0))
            : new BrepTrim(longRim, null, endsAtJoint, fittedLongTrim);
        var shortTrim = Trim(shortRim, endsAtJoint, new(cut, atJoint, 0), new(u1, atJoint, 0));
        if (endsAtJoint)
        {
            var outer = Trim(cap, false, new(u0, v0, 0), new(u1, v0, 0));
            boundary.AddTrimmedFace(wall, [outer, lastRail, shortTrim, longTrim, firstRail]);
        }
        else
        {
            var outer = Trim(cap, true, new(u0, v1, 0), new(u1, v1, 0));
            boundary.AddTrimmedFace(wall, [longTrim, shortTrim, lastRail, outer, firstRail]);
        }

        BrepTrim Trim(BrepEdgeId edge, bool reverse, Point3d from, Point3d to)
        {
            var curve = new LineSegment3d(from, to);
            var interval = boundary.GetEdge(edge).Interval;
            return new(edge, null, reverse, interval == new ParameterInterval(0, 1)
                ? curve : curve.ToBSplineCurve().Reparameterize(interval));
        }
    }

    private static Brep? BuildNativeUntrimmedRing(SweepProfile profile, Vector3d pathNormal,
        PathSweepSpan incomingSpan, PathSweepSpan outgoingSpan, BSplineCurve firstSection, BSplineCurve incomingRim,
        BSplineCurve outgoingRim, BSplineCurve lastSection, NativeUntrimmedRingJoint joint, NativeUntrimmedRingZones zones)
    {
        var firstPoint = firstSection.Evaluate(firstSection.DomainStart);
        var lastPoint = lastSection.Evaluate(lastSection.DomainStart);
        // The swept surface uses the authored section as U and travel as V.
        var incomingWall = CreateMiterBand(firstSection, incomingRim, incomingSpan.Entering).SwapUV();
        var longRange = new ParameterInterval(joint.LongEdge.DomainStart, joint.LongEdge.DomainEnd);
        // apply_vertex_join rebuilds the trims of the combined spatial curve. On the
        // incoming wall the rebuilt trim is the exact WR-680 cylinder section.
        if (!firstSection.TryReadOffsetCircle(SolidEffectiveZero * (1 + firstPoint.MaximumMagnitude), out var ring, out _) ||
            !SurfaceParameterCurves.TryRecoverCylinderSection(ring.Frame, incomingWall, incomingWall.ActiveSurfaceBounds,
                new(joint.LongEdge, longRange), out var sectionTrim) || sectionTrim is not ICurve3d fittedLongTrim)
            return null;

        var boundary = new SolidBoundary(zones.Original);
        var first = boundary.AddVertex(firstPoint);
        var seam = boundary.AddVertex(joint.Seam);
        var split = boundary.AddVertex(joint.Split);
        var last = boundary.AddVertex(lastPoint);
        var longRim = boundary.AddSplineEdge(joint.LongEdge, seam, split);
        var shortRim = boundary.AddSplineEdge(joint.ShortEdge, split, seam);
        var firstCap = boundary.AddSplineEdge(firstSection, first, first);
        var lastCap = boundary.AddSplineEdge(lastSection, last, last);

        ICurve3d incomingGuide = new LineSegment3d(firstPoint, incomingRim.Evaluate(incomingRim.DomainStart));
        ICurve3d outgoingGuide = new LineSegment3d(outgoingRim.Evaluate(outgoingRim.DomainStart), lastPoint);
        var incomingRail = boundary.AddEdge(incomingGuide, new(0, 1), first, seam);
        var outgoingRail = boundary.AddEdge(outgoingGuide, new(0, 1), seam, last);
        AddNativeUntrimmedRingWall(boundary, incomingWall, incomingRail, firstCap, longRim, shortRim,
            joint.IncomingCut, endsAtJoint: true, fittedLongTrim);
        AddNativeUntrimmedRingWall(boundary, CreateMiterBand(outgoingRim, lastSection, outgoingSpan.Entering).SwapUV(),
            outgoingRail, lastCap, longRim, shortRim, joint.OutgoingCut, endsAtJoint: false);
        AddCap(firstSection, firstCap, incomingSpan.Start, incomingSpan.Entering, reverse: true);
        AddCap(lastSection, lastCap, outgoingSpan.End, outgoingSpan.Leaving, reverse: false);

        var body = boundary.BuildSweep();
        var vertices = body.Vertices.ToArray();
        vertices[first.Index] = vertices[first.Index] with { Tolerance = zones.IncomingRail };
        vertices[last.Index] = vertices[last.Index] with { Tolerance = zones.OutgoingRail };
        vertices[seam.Index] = vertices[seam.Index] with { Tolerance = zones.SeamVertex };
        vertices[split.Index] = vertices[split.Index] with { Tolerance = zones.SplitVertex };
        var edges = body.Edges.ToArray();
        edges[longRim.Index] = edges[longRim.Index] with { Tolerance = zones.LongRim };
        edges[shortRim.Index] = edges[shortRim.Index] with { Tolerance = zones.ShortRim };
        edges[incomingRail.Index] = edges[incomingRail.Index] with { Tolerance = zones.IncomingRail };
        edges[outgoingRail.Index] = edges[outgoingRail.Index] with { Tolerance = zones.OutgoingRail };
        edges[firstCap.Index] = edges[firstCap.Index] with { Tolerance = zones.Original };
        edges[lastCap.Index] = edges[lastCap.Index] with { Tolerance = zones.Original };
        return new(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);

        void AddCap(BSplineCurve section, BrepEdgeId edge, Point3d origin, Vector3d direction, bool reverse)
        {
            var frame = MakeFrame(origin, pathNormal, pathNormal.Cross(direction).Scale(-1));
            var cap = profile with { Edges = [profile.Edges[0] with { Curve = section }], CapFrame = frame };
            AddProfileCaps(boundary, cap, frame, [edge], reverse, analytic: true);
        }
    }
}
