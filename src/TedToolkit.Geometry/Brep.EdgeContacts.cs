// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/edge_contacts.rs in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>A planar edge side with its outward plane and the direction into its trim.</summary>
/// <param name="Face">The adjacent face ID.</param>
/// <param name="Plane">The plane through a face vertex with the outward unit normal.</param>
/// <param name="Inward">The unit direction from the edge into the trimmed face.</param>
public readonly record struct BrepPlanarEdgeSide(BrepFaceId Face, Plane3d Plane, Vector3d Inward);

/// <summary>A straight edge with two distinct planar faces and no seam.</summary>
/// <param name="Edge">The edge ID in the source body.</param>
/// <param name="Segment">The segment from the edge's start vertex to its end vertex.</param>
/// <param name="FirstSide">The first face in the edge's use order.</param>
/// <param name="SecondSide">The other face in the edge's use order.</param>
public readonly record struct BrepPlanarSideEdge(BrepEdgeId Edge, LineSegment3d Segment,
    BrepPlanarEdgeSide FirstSide, BrepPlanarEdgeSide SecondSide);

/// <summary>A straight contact run and the space beside it.</summary>
/// <param name="Segment">The contact endpoints, in traversal order.</param>
/// <param name="StartGap">The signed gap at the start, negative for overlap.</param>
/// <param name="EndGap">The signed gap at the end, negative for overlap.</param>
/// <param name="AirDirection">The direction from the run into the space beside the contact.</param>
public readonly record struct BrepContactRun(LineSegment3d Segment, double StartGap, double EndGap, Vector3d AirDirection);

/// <summary>A straight edge of one body lying on a planar face of another in an open inside corner.</summary>
/// <param name="Edge">The contacting edge of the source body.</param>
/// <param name="AgainstFace">The source face facing the receiving face.</param>
/// <param name="RisingFace">The source face rising away from the receiving face.</param>
/// <param name="ReceivingFace">The face supporting the contact in the queried body.</param>
/// <param name="Run">The part of the edge over the face, with gaps measured along the receiving face's outward normal.</param>
public readonly record struct BrepEdgeOnFace(BrepEdgeId Edge, BrepFaceId AgainstFace, BrepFaceId RisingFace,
    BrepFaceId ReceivingFace, BrepContactRun Run);

/// <summary>A pair of edges alongside each other with adjacent faces flush.</summary>
/// <param name="FirstEdge">The edge from the first body.</param>
/// <param name="SecondEdge">The edge from the second body.</param>
/// <param name="FirstFlushFace">The flush face of the first body.</param>
/// <param name="SecondFlushFace">The flush face of the second body.</param>
/// <param name="Run">The shared stretch on the first edge with gaps measured from its facing face.</param>
public readonly record struct BrepFlushEdgeContact(BrepEdgeId FirstEdge, BrepEdgeId SecondEdge, BrepFaceId FirstFlushFace,
    BrepFaceId SecondFlushFace, BrepContactRun Run);

/// <summary>A part of a straight contact run that a body leaves open.</summary>
/// <param name="Parameters">The fractional interval on the supplied run, from 0 at its start to 1 at its end.</param>
/// <param name="Run">The open segment, with gaps interpolated from the supplied run.</param>
public readonly record struct BrepOpenContactStretch(ParameterInterval Parameters, BrepContactRun Run);

public sealed partial class Brep
{
    private static readonly double FlushFaceParallelCosine = Math.Cos(Math.PI / 360);
    private static readonly double StraightContactTangentSine = Math.Sin(Math.PI / 180);

    /// <summary>Finds straight edges longer than the tolerance with exactly two planar adjacent faces.</summary>
    /// <param name="tolerance">The positive, finite length and straightness tolerance.</param>
    /// <returns>The candidate edges with their endpoints, supporting planes, and inward directions.</returns>
    /// <remarks>Open-ended edges, seams, sheet borders, and nonmanifold edges with more than two faces are omitted.</remarks>
    /// <exception cref="ArithmeticException">A required planar boundary frame cannot be evaluated.</exception>
    public BrepPlanarSideEdge[] GetPlanarSideEdges(double tolerance = DefaultTolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return [];

        var planes = new Dictionary<BrepFaceId, Plane3d?>();
        var exterior = ReadExteriorContactSides();
        var result = new List<BrepPlanarSideEdge>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = _edges[i];
            var id = new BrepEdgeId(i);
            if (edge.Curve is null || edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                continue;
            var segment = new LineSegment3d(GetVertex(start).Point, GetVertex(end).Point);
            if (!(segment.End.OffsetFrom(segment.Start).Length > tolerance))
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face || !IsStraightContactCurve(edge.Curve, tolerance))
                continue;
            var first = ReadPlane(uses[0].Face);
            var second = ReadPlane(uses[1].Face);
            if (first is { } a && second is { } b)
                result.Add(new(id, segment, ReadSide(uses[0], a, edge.Interval.Midpoint),
                    ReadSide(uses[1], b, edge.Interval.Midpoint)));
        }
        return result.ToArray();

        Plane3d? ReadPlane(BrepFaceId face)
        {
            if (!planes.TryGetValue(face, out var plane))
            {
                plane = ReadContactPlane(face, exterior);
                planes.Add(face, plane);
            }
            return plane;
        }

        BrepPlanarEdgeSide ReadSide(BrepEdgeUseReference use, Plane3d plane, double parameter)
        {
            if (!TryGetEdgeUseBinormal(use, parameter, new(use.Face, use.IsUpper), out var frame, projectWhenTrimMissing: true))
                throw new ArithmeticException("A planar edge's inward direction could not be evaluated.");
            return new(use.Face, plane, frame.Binormal);
        }
    }

    /// <summary>Finds where the supplied edges make an open inside corner with this body's planar faces.</summary>
    /// <param name="edges">The straight planar-sided edges of another body.</param>
    /// <param name="reach">The maximum absolute gap at either end of a qualifying stretch.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for trims and minimum run length.</param>
    /// <returns>A contact for each contiguous trimmed stretch whose receiving face extends beyond the edge into the corner.</returns>
    public BrepEdgeOnFace[] FindEdgesOnFaces(ReadOnlySpan<BrepPlanarSideEdge> edges, double reach,
        double tolerance = DefaultTolerance)
    {
        if (edges.IsEmpty || !IsContactReachValid(reach, tolerance))
            return [];

        var exterior = ReadExteriorContactSides();
        var planes = new List<(BrepFaceId Face, Plane3d Plane)>();
        for (var i = 0; i < _faces.Length; i++)
            if (ReadContactPlane(new(i), exterior) is { } plane)
                planes.Add((new(i), plane));

        var preparation = PrepareRayQueries();
        var result = new List<BrepEdgeOnFace>();
        foreach (var side in edges)
            foreach (var (face, plane) in planes)
            {
                var against = side.FirstSide;
                var rising = side.SecondSide;
                var n = plane.Normal;
                var firstDot = against.Plane.Normal.Dot(n);
                var secondDot = rising.Plane.Normal.Dot(n);
                if (firstDot > secondDot)
                {
                    (against, rising) = (rising, against);
                    (firstDot, secondDot) = (secondDot, firstDot);
                }
                if (firstDot >= 0 || secondDot <= firstDot || rising.Inward.Dot(against.Plane.Normal) >= 0 ||
                    rising.Inward.Dot(n) <= 0)
                    continue;
                var segment = side.Segment;
                var h0 = ContactHeight(plane, segment.Start);
                var h1 = ContactHeight(plane, segment.End);
                if ((h0 > reach && h1 > reach) || (h0 < -reach && h1 < -reach))
                    continue;
                if (!against.Inward.Subtract(n.Scale(against.Inward.Dot(n))).TryNormalizeDirection(out var inward) ||
                    !rising.Inward.Subtract(inward).TryNormalizeDirection(out var air))
                    continue;

                foreach (var run in ReadPlanarContactRuns(face, plane, segment, tolerance, preparation))
                {
                    var startGap = ContactHeight(plane, run.Start);
                    var endGap = ContactHeight(plane, run.End);
                    if (Math.Abs(startGap) > reach || Math.Abs(endGap) > reach)
                        continue;
                    var probe = ContactFoot(plane, run.Evaluate(.5)).Along(inward, -10 * tolerance);
                    if (IsOnContactFace(face, probe, tolerance, preparation))
                        result.Add(new(side.Edge, against.Face, rising.Face, face, new(run, startGap, endGap, air)));
                }
            }
        return result.ToArray();
    }

    /// <summary>Finds pairs of edges alongside one another with flush adjacent faces.</summary>
    /// <param name="first">The planar-sided edges of the first body.</param>
    /// <param name="second">The planar-sided edges of the second body.</param>
    /// <param name="reach">The maximum separation over the shared run.</param>
    /// <param name="tolerance">The positive, finite coplanarity and minimum run length tolerance.</param>
    /// <returns>The qualifying pairs, measured from the first edge of each pair. Swapping the inputs preserves the pair membership.</returns>
    public static BrepFlushEdgeContact[] FindFlushEdgeContacts(ReadOnlySpan<BrepPlanarSideEdge> first,
        ReadOnlySpan<BrepPlanarSideEdge> second, double reach, double tolerance = DefaultTolerance)
    {
        if (!IsContactReachValid(reach, tolerance))
            return [];

        var result = new List<BrepFlushEdgeContact>();
        foreach (var a in first)
            foreach (var b in second)
            {
                AddIfFlush(a, b, a.FirstSide, a.SecondSide, b.FirstSide, b.SecondSide);
                AddIfFlush(a, b, a.FirstSide, a.SecondSide, b.SecondSide, b.FirstSide);
                AddIfFlush(a, b, a.SecondSide, a.FirstSide, b.FirstSide, b.SecondSide);
                AddIfFlush(a, b, a.SecondSide, a.FirstSide, b.SecondSide, b.FirstSide);
            }
        return result.ToArray();

        void AddIfFlush(BrepPlanarSideEdge a, BrepPlanarSideEdge b, BrepPlanarEdgeSide facingA, BrepPlanarEdgeSide flushA,
            BrepPlanarEdgeSide facingB, BrepPlanarEdgeSide flushB)
        {
            if (facingA.Plane.Normal.Dot(facingB.Plane.Normal) >= 0 ||
                flushA.Plane.Normal.Dot(flushB.Plane.Normal) < FlushFaceParallelCosine)
                return;
            if (MeasureFlushContact(a.Segment, b.Segment, facingA.Plane, flushA.Plane, reach, tolerance) is { } run &&
                MeasureFlushContact(b.Segment, a.Segment, facingB.Plane, flushB.Plane, reach, tolerance) is not null)
                result.Add(new(a.Edge, b.Edge, flushA.Face, flushB.Face, run));
        }
    }

    private static BrepContactRun? MeasureFlushContact(LineSegment3d first, LineSegment3d second, Plane3d facing,
        Plane3d flush, double reach, double tolerance)
    {
        if (!first.End.OffsetFrom(first.Start).TryGetLengthAndDirection(out var length, out var direction))
            return null;
        var s0 = second.Start.OffsetFrom(first.Start).Dot(direction);
        var s1 = second.End.OffsetFrom(first.Start).Dot(direction);
        var start = Math.Max(0, Math.Min(s0, s1));
        var end = Math.Min(length, Math.Max(s0, s1));
        if (Math.Abs(s1 - s0) <= tolerance || end - start <= tolerance)
            return null;
        var a0 = first.Start.Along(direction, start);
        var a1 = first.Start.Along(direction, end);
        var b0 = second.Evaluate((start - s0) / (s1 - s0));
        var b1 = second.Evaluate((end - s0) / (s1 - s0));
        if (b0.OffsetFrom(a0).Length > reach || b1.OffsetFrom(a1).Length > reach ||
            Math.Abs(ContactHeight(flush, b0)) > tolerance || Math.Abs(ContactHeight(flush, b1)) > tolerance)
            return null;
        var gap0 = ContactHeight(facing, b0);
        var gap1 = ContactHeight(facing, b1);
        return Math.Abs(gap0) <= reach && Math.Abs(gap1) <= reach
            ? new(new(a0, a1), gap0, gap1, flush.Normal) : null;
    }

    private IEnumerable<LineSegment3d> ReadPlanarContactRuns(BrepFaceId face, Plane3d plane, LineSegment3d segment,
        double tolerance, PreparedBrepRayQueries preparation)
    {
        var foot = new LineSegment3d(ContactFoot(plane, segment.Start), ContactFoot(plane, segment.End));
        if (!foot.End.OffsetFrom(foot.Start).TryGetLengthAndDirection(out var length, out var direction) ||
            !plane.Normal.Cross(direction).TryNormalizeDirection(out var across))
            yield break;

        var section = new Plane3d(foot.Start, across);
        var cuts = new SortedSet<double> { 0, 1 };
        foreach (var id in GetFaceBoundary(GetFace(face)).Edges)
        {
            var edge = GetEdge(id);
            if (edge.Curve is null || edge.Interval.Length == 0)
                continue;
            var curve = BrepCurveGeometry.ToBoundedSpline(edge, DefaultTolerance);
            foreach (var hit in curve.IntersectPlane(section, coplanarTolerance: DefaultTolerance))
            {
                AddCut(curve.Evaluate(hit.Parameters.Min));
                if (hit.IsRange)
                    AddCut(curve.Evaluate(hit.Parameters.Max));
            }
        }

        ParameterInterval? run = null;
        var lower = 0d;
        foreach (var upper in cuts)
        {
            if ((upper - lower) * length > tolerance &&
                IsOnContactFace(face, foot.Evaluate((lower + upper) / 2), tolerance, preparation))
            {
                if (run is { } prior && (lower - prior.Max) * length > tolerance)
                {
                    yield return new(segment.Evaluate(prior.Min), segment.Evaluate(prior.Max));
                    run = null;
                }
                run = new(run?.Min ?? lower, upper);
            }
            lower = upper;
        }
        if (run is { } last)
            yield return new(segment.Evaluate(last.Min), segment.Evaluate(last.Max));

        void AddCut(Point3d point)
        {
            var t = point.OffsetFrom(foot.Start).Dot(direction) / length;
            if (0 < t && t < 1)
                cuts.Add(t);
        }
    }

    private bool IsOnContactFace(BrepFaceId face, Point3d point, double tolerance, PreparedBrepRayQueries preparation)
    {
        var target = GetFace(face);
        foreach (var hit in target.Surface.SolvePoint(point, new(SurfacePointQuery.Intersect, tolerance)))
            if (preparation.ReadRegion(face).Contains(hit.Parameters.Min, tolerance, hit.Point))
                return true;
        return false;
    }

    private bool[] ReadExteriorContactSides()
    {
        var primary = new bool[_faces.Length];
        foreach (var region in _regions)
            if (region.IsExterior)
                foreach (var shell in region.Shells)
                    foreach (var use in GetShell(shell).Faces)
                        if (use.IsReversed == GetFace(use.Face).FirstSideIsReversed)
                            primary[use.Face.Index] = true;
        return primary;
    }

    private Plane3d? ReadContactPlane(BrepFaceId id, bool[] primaryExterior)
    {
        return ReadContactFaceFrame(id, primaryExterior) is { } frame && GetEdge(frame.Edge).StartVertex is { } vertex
            ? new Plane3d(GetVertex(vertex).Point, frame.Normal) : null;
    }

    private (BrepEdgeId Edge, Vector3d Normal)? ReadContactFaceFrame(BrepFaceId id, bool[] primaryExterior)
    {
        var face = GetFace(id);
        // Older primitive snapshots store their affine caps as splines, with zero authored face tolerance.
        var planar = face.Plane is not null ||
            (face.Tolerance == 0 ? face.NurbsForm.IsPlanar() : face.NurbsForm.IsPlanar(face.Tolerance));
        if (!planar)
            return null;
        var isReversed = primaryExterior[id.Index] ? face.FirstSideIsReversed : !face.FirstSideIsReversed;
        var loops = face.Loops;
        for (var loopIndex = 0; loopIndex < loops.Length; loopIndex++)
        {
            var loop = GetLoop(loops[loopIndex]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                if (loop.GetTrim(i).Edge is not { } edgeId)
                    continue;
                var edge = GetEdge(edgeId);
                if (TryGetFaceNormalAtEdge(new(id, isReversed), edgeId, out var normal))
                    return (edgeId, normal.Normal.Direction);
                if (!TryGetEdgeUseBinormal(new(id, loopIndex, i, isReversed),
                    edge.Interval.Midpoint, new(id, isReversed), out var frame, projectWhenTrimMissing: true))
                    throw new ArithmeticException("A planar face's outward normal could not be evaluated at its first edge.");
                return (edgeId, frame.FaceNormal);
            }
        }
        return null;
    }

    private static bool IsStraightContactCurve(ICurve3d curve, double tolerance)
    {
        if (curve is Line3d or LineSegment3d)
            return true;
        if (curve is BSplineCurve spline && spline.Weights.IsEmpty && spline.Degree == spline.ControlPoints.Length - 1)
        {
            var points = spline.ControlPoints;
            var span = points[^1].OffsetFrom(points[0]);
            if (!(span.Length >= tolerance))
                return false;
            var regular = span.Divide(spline.Degree);
            var i = 1;
            for (; i < points.Length; i++)
                if (points[i].OffsetFrom(points[i - 1]).Subtract(regular).Length > tolerance)
                    break;
            if (i == points.Length)
                return true;
        }
        var start = curve.DomainStart;
        var end = curve.DomainEnd;
        if (!(start < end && double.IsFinite(end - start)))
            return false;
        var previous = curve.Evaluate(start);
        var chord = curve.Evaluate(end, SplineKnotSide.Left).OffsetFrom(previous);
        if (!chord.TryGetLengthAndDirection(out var length, out var direction) || length < tolerance)
            return false;
        var step = chord.Scale(.125);
        for (var i = 1; i <= 8; i++)
        {
            var sample = curve.EvaluateJet(double.Lerp(start, end, i / 8d), i == 8 ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (sample.Position.OffsetFrom(previous).Subtract(step).Length > tolerance ||
                !sample.FirstDerivative.TryNormalizeDirection(out var tangent) ||
                direction.Cross(tangent).Length >= StraightContactTangentSine)
                return false;
            previous = sample.Position;
        }
        return true;
    }

    private static bool IsContactReachValid(double reach, double tolerance) =>
        double.IsFinite(reach) && reach >= 0 && double.IsFinite(tolerance) && tolerance > 0;

    private static double ContactHeight(Plane3d plane, Point3d point) => point.OffsetFrom(plane.Origin).Dot(plane.Normal);

    private static Point3d ContactFoot(Plane3d plane, Point3d point) => point.Along(plane.Normal, -ContactHeight(plane, point));
}
