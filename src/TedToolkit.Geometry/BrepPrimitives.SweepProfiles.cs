// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts loop preparation for SmPrimitiveCreation's profile sweeps, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static SweepProfile PrepareSweepProfile(ReadOnlySpan<BSplineCurve> curves, double tolerance,
        Func<Point3d, Vector3d> sweepDirection, Func<Point3d, Point3d>? snapVertex = null) =>
        BuildSweepProfile(SplitSweepCurves(curves, tolerance), tolerance, sweepDirection, snapVertex);

    private static SweepProfile BuildSweepProfile(BSplineCurve[] input, double tolerance,
        Func<Point3d, Vector3d> sweepDirection, Func<Point3d, Point3d>? snapVertex = null, List<int>? curveOrder = null)
    {
        var segments = input;
        Frame3d? capFrame = null;
        int[] loopSizes = [], regionSizes = [], loopParents = [];
        if (CurveLoops.TryOrder(input, out var ordering, tolerance) &&
            CurveLoops.TryGroupPlanarRegions(input, ordering, out var grouping, tolerance))
        {
            var plane = ordering.Plane;
            var reverse = plane.Normal.Dot(sweepDirection(plane.Origin)) > 0;
            var normal = reverse ? plane.Normal.Scale(-1) : plane.Normal;
            capFrame = Frame3d.FromPlane(normal, 0).Translate(plane.Origin.OffsetFrom(default));
            loopSizes = grouping.Loops.CurveCounts.ToArray();
            regionSizes = grouping.RegionLoopCounts.ToArray();
            loopParents = grouping.ParentLoopIndices;
            segments = new BSplineCurve[input.Length];
            var offset = 0;
            foreach (var size in loopSizes)
            {
                for (var i = 0; i < size; i++)
                {
                    var use = grouping.Loops.Curves[offset + (reverse ? size - 1 - i : i)];
                    segments[offset + i] = use.Reversed ^ reverse ? input[use.CurveIndex].Reverse() : input[use.CurveIndex];
                    curveOrder?.Add(use.CurveIndex);
                }
                offset += size;
            }
        }

        var vertices = new List<Point3d>();
        var edges = new ProfileEdge[segments.Length];
        for (var i = 0; i < segments.Length; i++)
        {
            var spline = segments[i];
            var points = spline.ControlPoints.ToArray();
            var start = AddVertex(points[0]);
            var end = AddVertex(points[^1]);
            points[0] = vertices[start];
            points[^1] = vertices[end];
            edges[i] = new(new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights), start, end);
        }
        return new(edges, vertices.ToArray(), capFrame, loopSizes, regionSizes, loopParents);

        int AddVertex(Point3d point)
        {
            if (snapVertex is { } snap)
                point = snap(point);
            for (var i = 0; i < vertices.Count; i++)
                if (point.OffsetFrom(vertices[i]).Length <= tolerance)
                    return i;
            var index = vertices.Count;
            vertices.Add(point);
            return index;
        }
    }

    private static BSplineCurve[] SplitSweepCurves(ReadOnlySpan<BSplineCurve> curves, double tolerance,
        bool normalizeParameters = true, bool requireParametricContinuity = false)
    {
        if (curves.IsEmpty)
            throw new ArgumentException("Supply at least one profile curve.", nameof(curves));
        if (!(tolerance > 0 && double.IsFinite(1000 * tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var pieces = new List<BSplineCurve>();
        foreach (var curve in curves)
        {
            ArgumentNullException.ThrowIfNull(curve);
            var first = curve.DomainStart;
            var previous = first;
            foreach (var knot in curve.Knots)
            {
                if (knot <= previous || knot >= curve.DomainEnd)
                    continue;
                previous = knot;
                var continuity = CurveContinuity.Evaluate(curve, knot);
                if ((requireParametricContinuity ? continuity.Parametric : continuity.Geometric) >= CurveContinuityOrder.First)
                    continue;
                AddPiece(curve, first, knot);
                first = knot;
            }
            AddPiece(curve, first, curve.DomainEnd);
        }
        return pieces.ToArray();

        void AddPiece(BSplineCurve source, double first, double last)
        {
            var curve = source.Extract(new(first, last));
            if (curve.ControlPoints.IndexOfAnyExcept(curve.ControlPoints[0]) < 0)
                throw new ArgumentException("A sweep profile curve collapses to a point.", nameof(curves));
            pieces.Add(normalizeParameters ? curve.Reparameterize(new(0, 1)) : curve);
        }
    }

    private static void AddProfileCaps(SolidBoundary boundary, SweepProfile profile, Frame3d frame, BrepEdgeId[] edges,
        bool reverse, bool analytic = false, bool joinTouchingBoundaries = false)
    {
        var chart = profile.CapFrame!.Value;
        var loopIndex = 0;
        var offset = 0;
        foreach (var loopCount in profile.RegionSizes)
        {
            var loops = new BrepEdgeUse[loopCount][];
            var bounds = Bounds2d.Empty;
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = new BrepEdgeUse[profile.LoopSizes[loopIndex++]];
                for (var j = 0; j < loop.Length; j++, offset++)
                {
                    var trim = ProjectCurve(profile.Edges[offset].Curve, chart, reverse);
                    foreach (var point in trim.ControlPoints)
                        bounds = bounds.Include(new Point2d(point.X, point.Y));
                    loop[j] = new(edges[offset], false, trim);
                }
                if (reverse)
                    ReverseLoop(loop);
                loops[i] = loop;
            }
            if (joinTouchingBoundaries && loops.Length > 1)
                loops = JoinCapLoopsAtSingleContacts(boundary, loops);
            var cap = reverse ? MakeFrame(frame.Origin, frame.YAxis, frame.XAxis) : frame;
            if (analytic)
                boundary.AddPlanarFace(new(cap.Origin, cap.XAxis, cap.YAxis), bounds, loops);
            else
                boundary.AddFace(CreatePlane(cap, bounds), loops);
        }
    }

    private static BrepEdgeUse[][] JoinCapLoopsAtSingleContacts(SolidBoundary boundary, BrepEdgeUse[][] loops)
    {
        var outer = loops[0];
        var inner = new List<BrepEdgeUse[]>();
        for (var i = 1; i < loops.Length; i++)
        {
            var hole = loops[i];
            var contacts = (from a in Enumerable.Range(0, outer.Length)
                            from b in Enumerable.Range(0, hole.Length)
                            where Start(outer[a]) == Start(hole[b])
                            select (Outer: a, Hole: b)).Take(2).ToArray();
            if (contacts is not [{ } contact])
            {
                inner.Add(hole);
                continue;
            }
            outer = [.. outer.AsSpan(0, contact.Outer), .. hole.AsSpan(contact.Hole), .. hole.AsSpan(0, contact.Hole),
                .. outer.AsSpan(contact.Outer)];
        }
        return [outer, .. inner];

        BrepVertexId Start(BrepEdgeUse use) => use.IsReversed ? boundary.End(use.Edge) : boundary.Start(use.Edge);
    }

    private static BSplineCurve ProjectCurve(BSplineCurve curve, Frame3d frame, bool swap = false)
    {
        return MapProfile(curve, point =>
        {
            var local = frame.DropToPlane(point);
            return swap ? new(local.Y, local.X, 0) : new(local.X, local.Y, 0);
        });
    }

    private static BSplineSurface CreateRuledSectionBand(BSplineCurve first, BSplineCurve last) =>
        BSplineSurface.CreateRuledBand(first, last);

    private static bool SweepSectionsAgree(BSplineCurve first, BSplineCurve last, double tolerance)
    {
        if (first.ControlPoints.Length != last.ControlPoints.Length)
            return false;
        for (var i = 0; i < first.ControlPoints.Length; i++)
            if (first.ControlPoints[i].OffsetFrom(last.ControlPoints[i]).Length > tolerance)
                return false;
        return true;
    }

    private sealed record SweepProfile(ProfileEdge[] Edges, Point3d[] Vertices, Frame3d? CapFrame,
        int[] LoopSizes, int[] RegionSizes, int[] LoopParents);

    private readonly record struct ProfileEdge(BSplineCurve Curve, int Start, int End);
}
