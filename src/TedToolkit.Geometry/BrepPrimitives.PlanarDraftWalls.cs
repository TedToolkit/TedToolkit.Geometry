// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight wall sections of solidcore/src/primitive/primitive_creation/p2/taper_walls.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private const double DraftStationRoundoff = 1e-14;

    private static bool HasSharpDraftCorner(BSplineCurve[] curves, Vector3d normal)
    {
        for (var i = 0; i < curves.Length; i++)
        {
            var previous = curves[(i + curves.Length - 1) % curves.Length];
            var current = curves[i];
            var a = previous.EvaluateWithDerivative(previous.DomainEnd, SplineKnotSide.Left).Derivative;
            var b = current.EvaluateWithDerivative(current.DomainStart, SplineKnotSide.Right).Derivative;
            if (a.TryNormalizeDirection(out var first) && b.TryNormalizeDirection(out var second) &&
                Math.Abs(Math.Atan2(normal.Dot(first.Cross(second)), first.Dot(second))) > 1e-6)
                return true;
        }
        return false;
    }

    private static bool IsStraightDraftWall(BSplineCurve curve, double tolerance)
    {
        var start = curve.ControlPoints[0];
        var chord = curve.ControlPoints[^1].OffsetFrom(start);
        var length = chord.Length;
        if (!(length > tolerance && double.IsFinite(length)))
            return false;
        var tangent = chord.Divide(length);
        foreach (var control in curve.ControlPoints)
        {
            var offset = control.OffsetFrom(start);
            var along = Math.Clamp(tangent.Dot(offset), 0, length);
            var rounding = CertifiedGeometry.Gamma(16) *
                (control.OffsetFrom(default).Length + start.OffsetFrom(default).Length + length);
            if (!(offset.Subtract(tangent.Scale(along)).Length + rounding <= tolerance))
                return false;
        }
        return true;
    }

    private static Brep? TryCreatePlanarDraftWalls(BSplineCurve[] curves, Vector3d normal, Vector3d direction,
        double height, double angle, bool capEnds, double tolerance)
    {
        if (curves.Length < 3 || !curves.All(curve => IsStraightDraftWall(curve, tolerance)))
            return null;

        var walls = new PlanarDraftWall[curves.Length];
        var magnitude = curves[0].ControlPoints[0].OffsetFrom(default).MaximumMagnitude;
        for (var i = 0; i < curves.Length; i++)
        {
            var start = curves[i].ControlPoints[0];
            var chord = curves[i].ControlPoints[^1].OffsetFrom(start);
            var length = chord.Length;
            var tangent = chord.Divide(length);
            if (!normal.Cross(tangent).TryNormalizeDirection(out var inward))
                return null;
            magnitude = Math.Max(magnitude, start.OffsetFrom(default).MaximumMagnitude);
            walls[i] = new(start, tangent, inward, length);
        }
        var movement = direction.Scale(height);
        var inset = Math.Abs(height) * Math.Tan(double.DegreesToRadians(angle)) * normal.Dot(direction);
        if (!double.IsFinite(inset))
            throw new ArithmeticException("The draft offset exceeds the finite coordinate range.");
        var numericalZone = Math.Min(tolerance / 64,
            CertifiedGeometry.Gamma(128) * Math.Max(1, Math.Max(magnitude, Math.Abs(height) + Math.Abs(inset))));
        for (var i = 0; i < walls.Length; i++)
        {
            var wall = walls[i];
            var next = (i + 1) % walls.Length;
            if (!(walls[next].Start.OffsetFrom(curves[i].ControlPoints[^1]).Length <= numericalZone) ||
                !(wall.Inward.Dot(walls[next].Tangent) > 1e-6))
                return null;
            foreach (var other in walls)
            {
                var delta = other.Start.OffsetFrom(wall.Start);
                if (wall.Inward.Dot(delta) < -numericalZone || Math.Abs(normal.Dot(delta)) > numericalZone)
                    return null;
            }
        }
        if (!(Math.Abs(height) > tolerance))
            throw new ArgumentException("The draft height must exceed the model tolerance.", nameof(height));

        var polygons = new List<Point2d>[walls.Length];
        for (var i = 0; i < walls.Length; i++)
            polygons[i] = ClipDraftSection(walls, i, inset);
        var apex = FindTerminalDraftApex(walls, polygons, movement, inset, tolerance);

        var boundary = new SolidBoundary();
        var points = new List<Point3d>();
        var sharedEdges = new Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId>();
        var bottom = new BrepVertexId[walls.Length];
        for (var i = 0; i < walls.Length; i++)
            bottom[i] = AddVertex(walls[i].Start);
        for (var i = 0; i < walls.Length; i++)
        {
            var next = bottom[(i + 1) % walls.Length];
            sharedEdges.Add((bottom[i], next), boundary.AddSplineEdge(curves[i], bottom[i], next));
        }

        var far = new List<BrepVertexId>();
        Point3d? farClosingWall = null;
        for (var i = 0; i < walls.Length; i++)
        {
            var wall = walls[i];
            var previous = walls[(i + walls.Length - 1) % walls.Length];
            var next = walls[(i + 1) % walls.Length];
            var before = DraftConstraint(wall, previous, inset);
            var after = DraftConstraint(wall, next, inset);
            var polygon = polygons[i];
            var step = movement.Add(wall.Inward.Scale(inset));
            var wallLoop = new List<BrepVertexId>(polygon.Count);
            var wallFar = new List<(BrepVertexId Id, double Along)>(2);
            foreach (var uv in polygon)
            {
                var fraction = uv.Y <= DraftStationRoundoff ? 0 : uv.Y >= 1 - DraftStationRoundoff ? 1 : uv.Y;
                var corner = after.Evaluate(uv) == 0 ? next.Start : before.Evaluate(uv) == 0 ? previous.Start : wall.Start;
                BrepVertexId id;
                if (fraction == 0)
                    id = uv.X <= wall.Length * .5 ? bottom[i] : bottom[(i + 1) % walls.Length];
                else
                {
                    var point = apex is { } closure && Math.Abs(fraction - closure.Fraction) <= DraftStationRoundoff
                        ? closure.Point : wall.Start.Along(wall.Tangent, uv.X).Along(step, fraction);
                    id = PlaceVertex(point, corner);
                }
                if (!wallLoop.Contains(id))
                    wallLoop.Add(id);
                if (fraction == 1 && !wallFar.Exists(vertex => vertex.Id == id))
                    wallFar.Add((id, uv.X));
            }
            if (wallLoop.Count < 3)
                throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, wall.Start);
            var outward = wall.Tangent.Cross(step).Scale(Math.Sign(height));
            AddFace(wallLoop, Frame3d.FromPlane(outward, 0).Translate(wall.Start.OffsetFrom(default)));
            if (wallFar.Count == 1)
                farClosingWall ??= wall.Start;
            foreach (var vertex in wallFar.OrderBy(vertex => vertex.Along))
                if (!far.Contains(vertex.Id))
                    far.Add(vertex.Id);
        }

        if (far.Count == 2)
            throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, farClosingWall ?? walls[0].Start);
        if (capEnds)
        {
            var profileChart = Frame3d.FromPlane(normal.Scale(Math.Sign(height)), 0).Translate(walls[0].Start.OffsetFrom(default));
            AddFace(bottom, Frame3d.FromPlane(profileChart.ZAxis.Scale(-1), 0).Translate(walls[0].Start.OffsetFrom(default)));
            if (far.Count >= 3)
                AddFace(far, profileChart.Translate(movement));
        }
        var result = boundary.BuildSweep();
        if (capEnds && !result.IsManifoldSolid)
            throw new ArithmeticException("The continued draft walls do not form a closed solid.");
        return result;

        BrepVertexId AddVertex(Point3d point)
        {
            var id = boundary.AddVertex(point);
            points.Add(point);
            return id;
        }

        BrepVertexId PlaceVertex(Point3d point, Point3d corner)
        {
            for (var i = 0; i < points.Count; i++)
            {
                var gap = point.OffsetFrom(points[i]).Length;
                if (gap <= numericalZone)
                    return new(i);
                if (gap <= tolerance)
                    throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, corner);
            }
            return AddVertex(point);
        }

        void AddFace(IReadOnlyList<BrepVertexId> vertices, Frame3d chart)
        {
            var loop = new BrepEdgeUse[vertices.Count];
            var bounds = Bounds2d.Empty;
            var area = 0d;
            var origin = chart.DropToPlane(points[vertices[0].Index]);
            for (var i = 0; i < loop.Length; i++)
            {
                var a = vertices[i];
                var b = vertices[(i + 1) % loop.Length];
                var pa = chart.DropToPlane(points[a.Index]);
                var pb = chart.DropToPlane(points[b.Index]);
                bounds = bounds.Include(pa);
                area += pa.OffsetFrom(origin).Cross(pb.OffsetFrom(origin));
                if (!sharedEdges.TryGetValue((a, b), out var edge))
                {
                    if (sharedEdges.TryGetValue((b, a), out edge))
                    {
                        loop[i] = new(edge, true, ProjectCurve(boundary.GetSplineEdge(edge), chart));
                        continue;
                    }
                    edge = boundary.AddSplineEdge(ProfileLine(points[a.Index], points[b.Index]), a, b);
                    sharedEdges.Add((a, b), edge);
                }
                loop[i] = new(edge, false, ProjectCurve(boundary.GetSplineEdge(edge), chart));
            }
            if (!double.IsFinite(area) || area == 0)
                throw new ArithmeticException("A continued draft wall has no oriented area.");
            if (area < 0)
                ReverseLoop(loop);
            boundary.AddPlanarFace(new(chart.Origin, chart.XAxis, chart.YAxis), bounds, [loop]);
        }
    }

    private readonly record struct PlanarDraftWall(Point3d Start, Vector3d Tangent, Vector3d Inward, double Length);

    private static List<Point2d> ClipDraftSection(PlanarDraftWall[] walls, int index, double inset)
    {
        var wall = walls[index];
        var before = DraftConstraint(wall, walls[(index + walls.Length - 1) % walls.Length], inset);
        var after = DraftConstraint(wall, walls[(index + 1) % walls.Length], inset);
        var lower = Math.BitDecrement(Math.Min(0, before.AtFarEnd));
        var upper = Math.BitIncrement(Math.Max(wall.Length, after.AtFarEnd));
        List<Point2d> polygon = [new(lower, 0), new(upper, 0), new(upper, 1), new(lower, 1)];
        // Every other wall cuts a half-plane in this chart. Its boundary is the
        // line-line crossing at every height, including crossings with new neighbors.
        for (var i = 0; i < walls.Length; i++)
            if (index != i)
                polygon = ClipDraftWall(polygon, DraftConstraint(wall, walls[i], inset));
        return polygon;
    }

    private static (Point3d Point, double Fraction)? FindTerminalDraftApex(PlanarDraftWall[] walls,
        List<Point2d>[] polygons, Vector3d movement, double inset, double tolerance)
    {
        if (inset <= 0)
            return null;
        var fraction = polygons.SelectMany(polygon => polygon).Max(point => point.Y);
        if (fraction <= DraftStationRoundoff)
            return null;
        // If every section endpoint is within the closure reach, the advancing walls
        // consume the entire final section within the B-rep tolerance.
        var reach = tolerance * (inset / (inset + movement.Length));
        Point3d? first = null;
        for (var i = 0; i < walls.Length; i++)
        {
            var wall = walls[i];
            var step = movement.Add(wall.Inward.Scale(inset));
            foreach (var uv in polygons[i])
            {
                if (Math.Abs(uv.Y - fraction) > DraftStationRoundoff)
                    continue;
                var point = wall.Start.Along(wall.Tangent, uv.X).Along(step, uv.Y);
                first ??= point;
                if (!(point.OffsetFrom(first.Value).Length <= reach))
                    return null;
            }
        }
        return first is { } at ? (at, fraction) : null;
    }

    private static DraftHalfPlane DraftConstraint(PlanarDraftWall wall, PlanarDraftWall other, double inset) =>
        new(other.Inward.Dot(wall.Tangent), inset * (other.Inward.Dot(wall.Inward) - 1),
            other.Inward.Dot(wall.Start.OffsetFrom(other.Start)));

    private readonly record struct DraftHalfPlane(double Along, double Rise, double Constant)
    {
        internal double AtFarEnd => -(Rise + Constant) / Along;

        internal double Evaluate(Point2d point)
        {
            var travel = Along * point.X;
            var offset = Rise * point.Y;
            var value = (travel + offset) + Constant;
            var band = CertifiedGeometry.Gamma(8) * (Math.Abs(travel) + Math.Abs(offset) + Math.Abs(Constant));
            return Math.Abs(value) <= band ? 0 : value;
        }
    }

    private static List<Point2d> ClipDraftWall(List<Point2d> input, DraftHalfPlane plane)
    {
        var output = new List<Point2d>(input.Count + 1);
        if (input.Count == 0)
            return output;
        var a = input[^1];
        var da = plane.Evaluate(a);
        foreach (var b in input)
        {
            var db = plane.Evaluate(b);
            if ((da < 0) != (db < 0) && da != 0 && db != 0)
            {
                var fraction = da / (da - db);
                output.Add(new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction)));
            }
            if (db >= 0)
                output.Add(b);
            (a, da) = (b, db);
        }
        return output;
    }
}
