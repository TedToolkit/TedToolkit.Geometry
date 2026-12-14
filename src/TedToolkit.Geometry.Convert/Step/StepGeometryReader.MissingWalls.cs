// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly/walls.rs and solidcore-kernel/src/eval/projected_wall.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const double MaximumMissingWallHeight = 5;
    private const double MaximumMissingWallNormalDot = 0.7071067811865476;
    private const double MachineEpsilon = 2.2204460492503131e-16;

    private sealed record StepWallPlan(int Bound, int Place, FaceBoundaryUse Use, StepWallGeometry Geometry, double Height);
    private sealed record StepWallGeometry(ISurface3d Surface, Circle3d? Projected, ParameterInterval ProjectedAngles,
        bool NaturalForward, Point3d Witness, Vector3d Normal);
    private readonly record struct StepWallHeight(double Parameter, double Height);

    private void RebuildMissingStepWalls(ulong id, PreparedStepFace[][] shells, StepFaceTopology topology, StepImportTrace? trace)
    {
        var uses = new Dictionary<int, List<PreparedStepFace>>();
        foreach (var face in shells.SelectMany(shell => shell))
            foreach (var bound in face.Bounds.Edges)
                foreach (var use in bound)
                {
                    if (!uses.TryGetValue(use.Edge, out var adjacent))
                        uses.Add(use.Edge, adjacent = []);
                    adjacent.Add(face);
                }

        var plans = new List<(int Shell, int Face, List<StepWallPlan> Walls)>();
        var claims = new Dictionary<int, int>();
        var tolerance = DistanceToleranceMillimeters;
        for (var shell = 0; shell < shells.Length; shell++)
            for (var face = 0; face < shells[shell].Length; face++)
            {
                if (PlanMissingStepWalls(shells[shell][face], uses, topology, tolerance) is not { } plan)
                    continue;
                plans.Add((shell, face, plan));
                foreach (var wall in plan)
                    claims[wall.Use.Edge] = claims.GetValueOrDefault(wall.Use.Edge) + 1;
            }

        var added = new List<PreparedStepFace>?[shells.Length];
        var bodyCount = shells.Sum(shell => shell.Length);
        var wallCount = 0;
        var highest = 0d;
        foreach (var (shell, face, walls) in plans)
        {
            if (walls.Any(wall => claims[wall.Use.Edge] != 1))
                continue;
            if (walls.Count > MaximumFacesPerImportedBody - bodyCount - wallCount)
                throw new StepGeometryException(id, $"The body exceeds {MaximumFacesPerImportedBody} faces after repairing missing walls.");
            var original = shells[shell][face];
            var rebuilt = RebuildStepFloor(original, walls, topology, tolerance);
            shells[shell][face] = rebuilt.Floor;
            (added[shell] ??= []).AddRange(rebuilt.Walls);
            wallCount += walls.Count;
            highest = Math.Max(highest, walls.Max(wall => wall.Height));
        }

        for (var shell = 0; shell < shells.Length; shell++)
            if (added[shell] is { } walls)
                shells[shell] = [.. shells[shell], .. walls];
        if (trace is not null)
        {
            trace.RebuiltWallCount = wallCount;
            trace.HighestRebuiltWall = highest;
        }
    }

    private static List<StepWallPlan>? PlanMissingStepWalls(PreparedStepFace floor,
        Dictionary<int, List<PreparedStepFace>> uses, StepFaceTopology topology, double tolerance)
    {
        if (floor.Surface is not PlanarSurface3d plane)
            return null;

        var plan = new List<StepWallPlan>();
        for (var bi = 0; bi < floor.Bounds.Edges.Count; bi++)
        {
            var bound = floor.Bounds.Edges[bi];
            for (var i = 0; i < bound.Length; i++)
            {
                var use = bound[i];
                var edge = ReadStepWallCarrier(topology, use.Edge);
                if (ReadStepWallExtrema(edge, plane.Origin, plane.Normal) is not { } heights)
                {
                    if (IsWithinPlanarStepReach(edge, plane))
                        continue;
                    return null;
                }
                var gap = Math.Max(Math.Abs(heights.Lower.Height), Math.Abs(heights.Upper.Height));
                if (PlanarSurfaceGapMargin * gap <= MaximumPlanarEdgeTolerance)
                    continue;
                if (gap > MaximumMissingWallHeight || gap <= 100 * tolerance || uses[use.Edge] is not [var first, var second])
                    return null;
                var atFirst = ReferenceEquals(first, floor);
                var atSecond = ReferenceEquals(second, floor);
                if (atFirst == atSecond)
                    return null;

                var record = topology.Edges[use.Edge];
                if (record.StartVertex is not { } start || record.EndVertex is not { } end ||
                    MakeProjectedStepWall(edge, plane, heights, tolerance) is not { } geometry ||
                    !StepWallStandsAcross(geometry, (atFirst ? second : first).Surface))
                    return null;
                if (geometry.Projected is null &&
                    !LineSegment3d.TryCreate(MovedPoint(start), MovedPoint(end), out _))
                    return null;
                plan.Add(new(bi, i, use, geometry, gap));
            }
        }
        if (plan.Count == 0)
            return null;

        var rebuilt = plan.Select(item => item.Use.Edge).ToHashSet();
        var moved = new HashSet<int>();
        foreach (var item in plan)
        {
            var edge = topology.Edges[item.Use.Edge];
            AddMovingVertex(edge.StartVertex);
            AddMovingVertex(edge.EndVertex);
        }
        foreach (var use in floor.Bounds.Edges.SelectMany(bound => bound))
        {
            var edge = topology.Edges[use.Edge];
            if (!rebuilt.Contains(use.Edge) &&
                (edge.StartVertex is { } start && moved.Contains(start) || edge.EndVertex is { } end && moved.Contains(end)))
                return null;
        }
        return plan;

        Point3d MovedPoint(int vertex) => MoveStepWallVertex(topology.Vertex(vertex), plane, tolerance) ?? Read(topology.Vertex(vertex).Point);

        void AddMovingVertex(int? vertex)
        {
            if (vertex is { } index && MoveStepWallVertex(topology.Vertex(index), plane, tolerance) is not null)
                moved.Add(index);
        }
    }

    private static (PreparedStepFace Floor, List<PreparedStepFace> Walls) RebuildStepFloor(PreparedStepFace floor, List<StepWallPlan> plan,
        StepFaceTopology topology, double tolerance)
    {
        var plane = (PlanarSurface3d)floor.Surface;
        var bounds = floor.Bounds.Edges.Select(bound => bound.ToArray()).ToList();
        var vertices = new Dictionary<int, int>();
        var rises = new Dictionary<int, int>();
        var walls = new List<PreparedStepFace>(plan.Count);
        foreach (var item in plan)
        {
            var edge = topology.Edges[item.Use.Edge];
            var start = edge.StartVertex!.Value;
            var end = edge.EndVertex!.Value;
            var closed = start == end;
            var projectedStart = ProjectVertex(start, closed);
            var projectedEnd = ProjectVertex(end, closed);
            var moved = item.Geometry.Projected is { } circle
                ? topology.AddStepWallEdge(circle, item.Geometry.ProjectedAngles, projectedStart, projectedEnd)
                : topology.AddStepWallLine(projectedStart, projectedEnd);

            bounds[item.Bound][item.Place] = new(moved, item.Use.IsReversed);

            var reverse = item.Use.IsReversed ^ floor.Reversed ^ floor.ShellFlip;
            var naturalReversed = (!reverse) != item.Geometry.NaturalForward;
            var projectedUse = new FaceBoundaryUse(moved, !reverse);
            var originalUse = new FaceBoundaryUse(item.Use.Edge, reverse);
            List<FaceBoundaryUse[]> wallBounds;
            if (closed)
                wallBounds = [[originalUse], [projectedUse]];
            else
            {
                var first = reverse ? end : start;
                var last = reverse ? start : end;
                var loop = new List<FaceBoundaryUse>(4) { originalUse };
                if (rises.TryGetValue(last, out var riseAtLast))
                    loop.Add(new(riseAtLast, false));
                loop.Add(projectedUse);
                if (rises.TryGetValue(first, out var riseAtFirst))
                    loop.Add(new(riseAtFirst, true));
                wallBounds = [loop.ToArray()];
            }
            if (naturalReversed)
            {
                foreach (var bound in wallBounds)
                {
                    Array.Reverse(bound);
                    for (var i = 0; i < bound.Length; i++)
                        bound[i] = bound[i] with { IsReversed = !bound[i].IsReversed };
                }
            }
            walls.Add(new(floor.Id, 0, item.Geometry.Surface, new(wallBounds, [], true),
                ImplicitPlane: false, Reversed: naturalReversed, ShellFlip: false, Seam: null));
        }
        return (floor with { Bounds = floor.Bounds with { Edges = bounds } }, walls);

        int ProjectVertex(int original, bool closed)
        {
            if (!vertices.TryGetValue(original, out var projected))
            {
                if (MoveStepWallVertex(topology.Vertex(original), plane, tolerance) is not { } next)
                    return original;
                projected = topology.AddVertex(next);
                vertices.Add(original, projected);
            }
            if (!closed && !rises.ContainsKey(original))
                rises.Add(original, topology.AddStepWallLine(original, projected));
            return projected;
        }
    }

    private static Point3d? MoveStepWallVertex(VertexRecord vertex, PlanarSurface3d plane, double tolerance)
    {
        var point = Read(vertex.Point);
        var height = point.OffsetFrom(plane.Origin).Dot(plane.Normal);
        return Math.Abs(height) > Math.Max(vertex.Tolerance, tolerance) ? point.Along(plane.Normal, -height) : null;
    }

    private static StepWallGeometry? MakeProjectedStepWall(SurfaceBoundaryEdge edge, PlanarSurface3d floor,
        (StepWallHeight Lower, StepWallHeight Upper) heights, double tolerance)
    {
        var (lower, upper) = heights;
        var normal = floor.Normal;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)) || lower.Height < -tolerance && upper.Height > tolerance)
            return null;
        var far = Math.Abs(lower.Height) > Math.Abs(upper.Height) ? lower : upper;
        var jet = edge.Curve.EvaluateJet(far.Parameter,
            far.Parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
        var point = jet.Position;
        if (!jet.FirstDerivative.Cross(normal.Scale(-Math.Sign(far.Height))).TryNormalizeDirection(out var outward))
            return null;

        if (edge.Curve is Circle3d circle)
        {
            var frame = circle.Frame;
            var offset = frame.Origin.OffsetFrom(floor.Origin).Dot(normal);
            if (frame.ZAxis.Cross(normal).Length * Math.Max(circle.Radius, Math.Abs(offset)) <= tolerance)
            {
                var relative = point.OffsetFrom(frame.Origin);
                var radial = relative.Subtract(frame.ZAxis.Scale(relative.Dot(frame.ZAxis)));
                if (!radial.TryNormalizeDirection(out var wallNormal))
                    return null;
                var projected = new Circle3d(frame.Translate(normal.Scale(-offset)), circle.Radius);
                return new(new CylinderSurface3d(frame, circle.Radius), projected, edge.Interval,
                    outward.Dot(radial) > 0, point, wallNormal);
            }
        }
        if (edge.Curve is not (Line3d or LineSegment3d or Circle3d))
            return null;
        var start = Project(edge.Curve.Evaluate(edge.Interval.Min));
        var end = Project(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
        var chord = end.OffsetFrom(start);
        if (!(chord.Length > 10 * tolerance && double.IsFinite(chord.Length)) ||
            !chord.TryNormalizeDirection(out var x) || ReadStepWallTurns(edge, x) is not { Length: 0 } ||
            !x.Cross(normal).TryNormalizeDirection(out var z))
            return null;
        if (ReadStepWallExtrema(edge, start, z) is not { } radialHeights ||
            Math.Max(Math.Abs(radialHeights.Lower.Height), Math.Abs(radialHeights.Upper.Height)) > tolerance)
            return null;

        return new(new PlanarSurface3d(start, x, z.Cross(x)), null, default, outward.Dot(z) > 0, point, z);

        Point3d Project(Point3d p) => p.Along(normal, -p.OffsetFrom(floor.Origin).Dot(normal));
    }

    private static bool StepWallStandsAcross(StepWallGeometry wall, ISurface3d neighbor)
    {
        try
        {
            if (!new SurfaceProjector(neighbor).TryProject(wall.Witness, out var foot, MaximumPlanarEdgeTolerance))
                return false;
            var (_, u, v) = neighbor.EvaluateWithDerivatives(foot.Parameters.X, foot.Parameters.Y);
            return u.Cross(v).TryNormalizeDirection(out var normal) &&
                Math.Abs(normal.Dot(wall.Normal)) <= MaximumMissingWallNormalDot;
        }
        catch (Exception error) when (IsImportFailure(error))
        {
            return false;
        }
    }

    private static SurfaceBoundaryEdge ReadStepWallCarrier(StepFaceTopology topology, int index)
    {
        var modeled = topology.Modeled[index];
        var label = topology.Edges[index].CurveLabel;
        if (label is not (CircleRecord or EllipseRecord))
            return modeled;

        // The imported conic is stored with a rational quarter-arc clock. Extrema and normal
        // projections use the labeled analytic carrier and its angular stations.
        var angles = new ParameterInterval(ConicSplineForm.AngleAtParameter(modeled.Interval.Min),
            ConicSplineForm.AngleAtParameter(modeled.Interval.Max));
        return new(BrepConverter.ReadCurve(label), angles);
    }

    private static (StepWallHeight Lower, StepWallHeight Upper)? ReadStepWallExtrema(
        SurfaceBoundaryEdge edge, Point3d origin, Vector3d axis)
    {
        if (ReadStepWallTurns(edge, axis) is not { } turns)
            return null;
        var lower = At(edge.Interval.Min);
        var upper = At(edge.Interval.Max, SplineKnotSide.Left);
        if (!double.IsFinite(lower.Height) || !double.IsFinite(upper.Height))
            return null;
        if (lower.Height > upper.Height)
            (lower, upper) = (upper, lower);
        foreach (var turn in turns)
        {
            var point = At(turn);
            if (!double.IsFinite(point.Height))
                return null;
            if (point.Height < lower.Height)
                lower = point;
            if (point.Height > upper.Height)
                upper = point;
        }
        return (lower, upper);

        StepWallHeight At(double t, SplineKnotSide side = SplineKnotSide.Right) =>
            new(t, edge.Curve.Evaluate(t, side).OffsetFrom(origin).Dot(axis));
    }

    private static double[]? ReadStepWallTurns(SurfaceBoundaryEdge edge, Vector3d axis)
    {
        var interval = edge.Interval;
        if (!interval.IsBounded)
            return null;
        if (edge.Curve is Line3d or LineSegment3d)
            return [];
        (Frame3d Frame, double RadiusX, double RadiusY)? conic = edge.Curve switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => null,
        };
        if (conic is not { } form)
            return null;
        var (frame, rx, ry) = form;
        var slack = 32 * MachineEpsilon * (1 + interval.MaximumMagnitude);
        if (interval.Length > Math.Tau + slack)
            return null;
        var x = frame.XAxis.Dot(axis) * rx;
        var y = frame.YAxis.Dot(axis) * ry;
        if (x == 0 && y == 0)
            return [];
        var phase = Math.Atan2(y, x);
        return new[] { phase, phase + Math.PI }.Select(t => t + Math.Tau * Math.Ceiling((interval.Min - t) / Math.Tau))
            .Where(t => t > interval.Min + slack && t < interval.Max - slack).ToArray();
    }

    private static bool IsWithinPlanarStepReach(SurfaceBoundaryEdge edge, PlanarSurface3d plane)
    {
        var limit = MaximumPlanarEdgeTolerance / PlanarSurfaceGapMargin;
        return edge.Curve switch
        {
            BSplineCurve spline when spline.Weights.IsEmpty || spline.Weights.ToArray().All(weight => weight > 0) =>
                spline.ControlPoints.ToArray().All(Inside),
            HomogeneousBSplineCurve spline => spline.ControlPoints.ToArray().All(control =>
                control.Weight > 0 && Inside(new Point3d(control.Numerator.X / control.Weight,
                    control.Numerator.Y / control.Weight, control.Numerator.Z / control.Weight))),
            Polyline3d polyline => polyline.Points.ToArray().All(Inside),
            _ => false,
        };

        bool Inside(Point3d point) => Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= limit;
    }

    private sealed partial class StepFaceTopology
    {
        internal int AddStepWallLine(int start, int end)
        {
            if (!LineSegment3d.TryCreate(Read(Vertex(start).Point), Read(Vertex(end).Point), out var line))
                throw new ArithmeticException("A projected STEP wall side has no length.");
            return AddStepWallEdge(line, new(0, 1), start, end);
        }

        internal int AddStepWallEdge(ICurve3d curve, ParameterInterval interval, int start, int end)
        {
            var index = Edges.Count;
            var record = new EdgeRecord(BrepConverter.WriteCurve(curve), interval.Min, interval.Max, start, end, false, null);
            if (curve is Circle3d)
                record = BrepConverter.WithAnalyticEdgeForm(record);
            AddEdge(record);
            return index;
        }
    }
}
