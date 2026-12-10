// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the concentric BallPatch offset in offset/offset_executive/p2.rs for SolidCore #2484.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private enum RoundedBoxWallFaceKind { Plane, Cylinder, Ball }

    private readonly record struct RoundedBoxWallFace(RoundedBoxWallFaceKind Kind, int Axis, int Mask);

    private Brep? TryShellClosedRoundedBox(double thickness, double tolerance, CancellationToken cancellationToken,
        ShellLineage? lineage)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length) != (26, 48, 24))
            return null;

        var sides = ReadOutwardSides();
        var planes = new List<(int Index, PlanarSurface3d Plane, Vector3d Normal)>(6);
        BallPatchLabel? firstBall = null;
        var maxCoordinate = 1d;
        foreach (var vertex in _vertices)
            maxCoordinate = Math.Max(maxCoordinate, vertex.Point.MaximumMagnitude);
        var directionRoom = CertifiedGeometry.Gamma(256);
        var resolution = maxCoordinate * CertifiedGeometry.Gamma(1024);
        var modelTolerance = Tolerance > 0 ? Math.Min(tolerance, Tolerance) : tolerance;
        if (!(resolution > 0 && resolution < modelTolerance / 8))
            return null;

        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (sides[i] is not { } reversed || face.Loops.Length != 1 || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.OffsetDefinition is not null || face.ScrewSweepDefinition is not null)
                return null;
            var loop = GetLoop(face.Loops[0]);
            if (face is { Plane: { } plane, SurfaceLabel: null } && loop.Edges.Length == 4 && loop.TrimCount == 4)
            {
                if (!plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                    return null;
                planes.Add((i, plane, reversed ? normal.Scale(-1) : normal));
            }
            else if (face.SurfaceLabel is BallPatchLabel ball && loop.Edges.Length == 3 && loop.TrimCount is 3 or 4)
                firstBall ??= ball;
            else if (face.SurfaceLabel is not CylinderFaceLabel || loop.Edges.Length != 4 || loop.TrimCount != 4)
                return null;
        }
        if (planes.Count != 6 || firstBall is not { } seed || !(seed.Radius + thickness > tolerance) ||
            Math.Abs(thickness) <= resolution || !double.IsFinite(seed.Radius + thickness))
            return null;

        var x = planes[0].Normal;
        var across = planes.FindIndex(plane => Math.Abs(x.Dot(plane.Normal)) <= directionRoom);
        if (across < 0 || !Frame3d.TryCreateOrthonormal(seed.Center, x, planes[across].Normal, out var frame))
            return null;

        Vector3d[] axes = [frame.XAxis, frame.YAxis, frame.ZAxis];
        var lower = new double[3];
        var upper = new double[3];
        var supportKeys = new RoundedBoxWallFace[_faces.Length];
        var maps = new Transform3d[_faces.Length];
        var supports = new HashSet<RoundedBoxWallFace>();
        foreach (var (index, plane, normal) in planes)
        {
            var axis = FindAxis(normal);
            if (axis < 0)
                return null;
            var positive = normal.Dot(axes[axis]) > 0;
            var key = new RoundedBoxWallFace(RoundedBoxWallFaceKind.Plane, axis, positive ? 1 << axis : 0);
            if (!supports.Add(key))
                return null;
            (positive ? upper : lower)[axis] = Coordinate(frame.ToLocal(plane.Origin), axis);
            supportKeys[index] = key;
            maps[index] = Translate(normal.Scale(thickness));
        }

        var innerLower = new double[3];
        var innerUpper = new double[3];
        for (var axis = 0; axis < axes.Length; axis++)
        {
            innerLower[axis] = lower[axis] + seed.Radius;
            innerUpper[axis] = upper[axis] - seed.Radius;
            if (!(innerUpper[axis] - innerLower[axis] > 8 * resolution))
                return null;
        }

        var movedFaces = new BrepFace[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (face.SurfaceLabel is BallPatchLabel ball)
            {
                if (!(ball.Radius + thickness > tolerance) || !Near(ball.Radius, seed.Radius) || !face.TryGetBallPatch(out _) ||
                    !ReadCornerMask(frame.ToLocal(ball.Center), -1, out var mask) ||
                    !ControlsInSector(face, -1, mask))
                    return null;
                var key = new RoundedBoxWallFace(RoundedBoxWallFaceKind.Ball, -1, mask);
                if (!supports.Add(key))
                    return null;
                supportKeys[i] = key;
                var ratio = (ball.Radius + thickness) / ball.Radius;
                maps[i] = Centered(ball.Center, new(ratio, 0, 0), new(0, ratio, 0), new(0, 0, ratio));
                movedFaces[i] = MapFace(face, maps[i], reverse: false)
                    .WithSurfaceLabel(new BallPatchLabel(ball.Center, ball.Radius + thickness));
            }
            else if (face.SurfaceLabel is CylinderFaceLabel cylinder)
            {
                var direction = cylinder.Frame.ZAxis;
                var axis = FindAxis(direction);
                if (axis < 0 || !(cylinder.Radius + thickness > tolerance) || !Near(cylinder.Radius, seed.Radius) ||
                    !ReadCornerMask(frame.ToLocal(cylinder.Frame.Origin), axis, out var mask) ||
                    !face.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
                    !ControlsInSector(face, axis, mask))
                    return null;
                var key = new RoundedBoxWallFace(RoundedBoxWallFaceKind.Cylinder, axis, mask);
                if (!supports.Add(key))
                    return null;
                supportKeys[i] = key;
                var ratio = (cylinder.Radius + thickness) / cylinder.Radius;
                maps[i] = Centered(cylinder.Frame.Origin, Constrain(new(1, 0, 0)), Constrain(new(0, 1, 0)), Constrain(new(0, 0, 1)));
                movedFaces[i] = MapFace(face, maps[i], reverse: false)
                    .WithSurfaceLabel(cylinder with { Radius = cylinder.Radius + thickness });

                Vector3d Constrain(Vector3d column) => column.Scale(ratio).Add(direction.Scale(column.Dot(direction) * (1 - ratio)));
            }
            else
                movedFaces[i] = MapFace(face, maps[i], reverse: false);
        }
        if (supports.Count(key => key.Kind == RoundedBoxWallFaceKind.Ball) != 8 ||
            supports.Count(key => key.Kind == RoundedBoxWallFaceKind.Cylinder) != 12)
            return null;

        var vertexSlots = new (int Axis, int Mask)[_vertices.Length];
        var usedSites = new HashSet<(int Axis, int Mask)>();
        var movedVertices = (BrepVertex[])_vertices.Clone();
        for (var i = 0; i < _vertices.Length; i++)
        {
            var local = frame.ToLocal(_vertices[i].Point);
            var outerAxis = -1;
            var outerMask = 0;
            for (var axis = 0; axis < axes.Length; axis++)
            {
                var coordinate = Coordinate(local, axis);
                var high = Near(coordinate, upper[axis]);
                if (!high && !Near(coordinate, lower[axis]))
                    continue;
                if (outerAxis >= 0)
                    return null;
                outerAxis = axis;
                outerMask = high ? 1 << axis : 0;
            }

            if (outerAxis < 0 || !ReadCornerMask(local, outerAxis, out var mask) ||
                !usedSites.Add((outerAxis, mask | outerMask)))
                return null;
            vertexSlots[i] = (outerAxis, mask | outerMask);
            var sign = outerMask == 0 ? -1 : 1;
            movedVertices[i] = _vertices[i] with { Point = _vertices[i].Point.Along(axes[outerAxis], sign * thickness) };
        }

        var movedEdges = new BrepEdge[_edges.Length];
        var pairs = new HashSet<(int Cylinder, int Other)>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                GetRadialEdgeUses(new(i)) is not [var a, var b])
                return null;
            if (supportKeys[a.Face.Index].Kind != RoundedBoxWallFaceKind.Cylinder)
                (a, b) = (b, a);
            var round = supportKeys[a.Face.Index];
            var neighbor = supportKeys[b.Face.Index];
            if (round.Kind != RoundedBoxWallFaceKind.Cylinder || !pairs.Add((a.Face.Index, b.Face.Index)))
                return null;

            var first = vertexSlots[start.Index];
            var last = vertexSlots[end.Index];
            var axialBit = 1 << round.Axis;
            if (neighbor.Kind == RoundedBoxWallFaceKind.Plane)
            {
                if (neighbor.Axis == round.Axis || (round.Mask & (1 << neighbor.Axis)) != neighbor.Mask ||
                    first.Axis != neighbor.Axis || last.Axis != neighbor.Axis ||
                    (first.Mask & ~axialBit) != round.Mask || (last.Mask & ~axialBit) != round.Mask ||
                    (first.Mask ^ last.Mask) != axialBit)
                    return null;
            }
            else if (neighbor.Kind != RoundedBoxWallFaceKind.Ball || (neighbor.Mask & ~axialBit) != round.Mask ||
                first.Mask != neighbor.Mask || last.Mask != neighbor.Mask || first.Axis == last.Axis ||
                first.Axis == round.Axis || last.Axis == round.Axis)
                return null;

            // Both adjacent surface maps agree on their shared edge: a plane translates a tangent ruling,
            // and a concentric ball scales the circular section at the cylinder's axial end.
            var map = maps[b.Face.Index];
            var label = MapEdgeLabel(edge.CurveLabel, map);
            if (edge.CurveLabel is not null && label is null)
                return null;
            movedEdges[i] = (edge with { Curve = MapCurve(edge.Curve, map), CurveLabel = label })
                .WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, map));
        }

        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            return null;
        var moved = ReadMovedBody();
        if (!moved.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
        {
            // Each shared point is represented independently by its mapped carrier and its vertex.
            // The verified source and the support maps bound newly introduced endpoint differences to roundoff.
            foreach (var edge in movedEdges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!CoverEndpoint(edge.StartVertex!.Value, edge.Curve.Evaluate(edge.Interval.Min), edge.Tolerance) ||
                    !CoverEndpoint(edge.EndVertex!.Value, edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), edge.Tolerance))
                    return null;
            }
            moved = ReadMovedBody();
            var validation = moved.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
            if (!validation.IsValid)
            {
                if (validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps || gaps.Issues.IsEmpty)
                    return null;
                foreach (var issue in gaps.Issues)
                {
                    if (issue.Vertex is not { } vertex || !(issue.Distance <= resolution))
                        return null;
                    // Full validation compares each incident support gap to half the vertex zone.
                    var current = movedVertices[vertex.Index];
                    movedVertices[vertex.Index] = current with
                    {
                        Tolerance = Math.Max(current.Tolerance, Math.BitIncrement(2 * issue.Distance)),
                    };
                }
                moved = ReadMovedBody();
                if (!moved.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                    return null;
            }
        }
        if (!moved.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            return null;

        var (outer, inner) = thickness < 0 ? (this, moved) : (moved, this);
        var pair = BrepStitcher.Compose([outer, inner]);
        BrepFaceUse[] outside = [.. Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i)))];
        BrepFaceUse[] inside = [.. outside.Select(use => new BrepFaceUse(new(use.Face.Index + _faces.Length), !use.IsReversed))];
        var result = BuildNestedWall(pair, outside, [inside], tolerance, cancellationToken);
        if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        lineage?.ReadClosedBoundary(_faces.Length, _edges.Length);
        return result;

        Brep ReadMovedBody() => new(movedVertices, movedEdges, _loops, movedFaces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);

        bool CoverEndpoint(BrepVertexId id, Point3d endpoint, double edgeTolerance)
        {
            var vertex = movedVertices[id.Index];
            if (!CurveGapQueries.TryBoundPointDistance(endpoint, vertex.Point, out var bound))
                return false;
            if (bound <= edgeTolerance + vertex.Tolerance)
                return true;
            if (bound > resolution)
                return false;
            movedVertices[id.Index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, Math.BitIncrement(2 * bound)) };
            return true;
        }

        bool Near(double a, double b) => Math.Abs(a - b) <= resolution;

        int FindAxis(Vector3d direction)
        {
            for (var axis = 0; axis < axes.Length; axis++)
            {
                var candidate = direction.Dot(axes[axis]) < 0 ? axes[axis].Scale(-1) : axes[axis];
                if (direction.Subtract(candidate).Length <= directionRoom)
                    return axis;
            }
            return -1;
        }

        bool ReadCornerMask(Point3d point, int except, out int mask)
        {
            mask = 0;
            for (var axis = 0; axis < axes.Length; axis++)
            {
                if (axis == except)
                    continue;
                var coordinate = Coordinate(point, axis);
                if (Near(coordinate, innerUpper[axis]))
                    mask |= 1 << axis;
                else if (!Near(coordinate, innerLower[axis]))
                    return false;
            }
            return true;
        }

        bool ControlsInSector(BrepFace face, int direction, int mask)
        {
            foreach (var point in face.NurbsForm.ControlPoints)
            {
                var local = frame.ToLocal(point);
                for (var axis = 0; axis < axes.Length; axis++)
                {
                    var value = Coordinate(local, axis);
                    var high = (mask & (1 << axis)) != 0;
                    var min = axis == direction ? innerLower[axis] : high ? innerUpper[axis] : lower[axis];
                    var max = axis == direction ? innerUpper[axis] : high ? upper[axis] : innerLower[axis];
                    if (!(min - resolution <= value && value <= max + resolution))
                        return false;
                }
            }
            return true;
        }

        static double Coordinate(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;

        static Transform3d Translate(Vector3d delta) => new(delta.AsPoint(), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));

        static Transform3d Centered(Point3d fixedPoint, Vector3d xAxis, Vector3d yAxis, Vector3d zAxis)
        {
            var image = xAxis.Scale(fixedPoint.X).Add(yAxis.Scale(fixedPoint.Y)).Add(zAxis.Scale(fixedPoint.Z));
            return new(fixedPoint.OffsetFrom(default).Subtract(image).AsPoint(), xAxis, yAxis, zAxis);
        }
    }
}
