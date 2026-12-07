// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent opening continuation in offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record StadiumOpening(Frame3d Frame, double Radius, double Length, double Height, BrepFaceId ClosedEnd,
        BrepFaceId LowWall, BrepFaceId HighWall, BrepFaceId Bottom, BrepFaceId Top);

    private StadiumOpening? ReadStadiumOpening(BrepFaceId opening, double wall, double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 6 || GetFace(opening).Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d openCylinder ||
            ReadStadiumEnd(opening, wall, cancellationToken) is not { } openEnd)
            return null;
        var closed = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            id != opening && !openEnd.Walls.Contains(id) && !openEnd.Caps.Contains(id));
        if (GetFace(closed).Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d closedCylinder ||
            Math.Abs(closedCylinder.Radius - openCylinder.Radius) > tolerance ||
            closedCylinder.Frame.ZAxis.Cross(openCylinder.Frame.ZAxis).Length > 1e-12 ||
            ReadStadiumEnd(closed, wall, cancellationToken) is not { } closedEnd ||
            !closedEnd.Walls.ToHashSet().SetEquals(openEnd.Walls) || !closedEnd.Caps.ToHashSet().SetEquals(openEnd.Caps))
            return null;

        var axis = openCylinder.Frame.ZAxis;
        var closedOrigin = closedCylinder.Frame.Origin;
        var between = openCylinder.Frame.Origin.OffsetFrom(closedOrigin);
        var horizontal = between.Subtract(axis.Scale(between.Dot(axis)));
        var first = GetEdge(openEnd.Rulings[0]);
        var begin = first.Curve.Evaluate(first.Interval.Min);
        var end = first.Curve.Evaluate(first.Interval.Max);
        var beginHeight = begin.OffsetFrom(closedOrigin).Dot(axis);
        var endHeight = end.OffsetFrom(closedOrigin).Dot(axis);
        var height = Math.Abs(endHeight - beginHeight);
        var center = closedOrigin.Along(axis, Math.Min(beginHeight, endHeight));
        if (!(horizontal.Length > tolerance && height > tolerance) ||
            !Frame3d.TryCreateFromStep(center, axis, horizontal, out var frame))
            return null;
        foreach (var edgeId in openEnd.Rulings.Concat(closedEnd.Rulings))
        {
            var edge = GetEdge(edgeId);
            var lo = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min)).Z;
            var hi = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max)).Z;
            if (Math.Abs(Math.Min(lo, hi)) > tolerance || Math.Abs(Math.Max(lo, hi) - height) > tolerance)
                return null;
        }

        var lowFirst = frame.ToLocal(begin).Y < 0;
        var low = lowFirst ? openEnd.Walls[0] : openEnd.Walls[1];
        var high = lowFirst ? openEnd.Walls[1] : openEnd.Walls[0];
        if (!OnLevel(openEnd.Caps[0], 0) && !OnLevel(openEnd.Caps[1], 0))
            return null;
        var bottom = OnLevel(openEnd.Caps[0], 0) ? openEnd.Caps[0] : openEnd.Caps[1];
        var top = bottom == openEnd.Caps[0] ? openEnd.Caps[1] : openEnd.Caps[0];
        return OnLevel(top, height) ? new(frame, openCylinder.Radius, horizontal.Length, height, closed, low, high, bottom, top) : null;

        bool OnLevel(BrepFaceId face, double level)
        {
            var entity = GetFace(face);
            if (entity.Loops.Length != 1 || GetLoop(entity.Loops[0]).TrimCount != 4)
                return false;
            var plane = entity.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(entity.Surface, relativeTolerance: 0);
            return plane is not null && plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) &&
                normal.Cross(axis).Length <= 1e-12 && Math.Abs(frame.ToLocal(plane.Origin).Z - level) <= tolerance;
        }
    }

    private (BrepEdgeId[] Rulings, BrepFaceId[] Walls, BrepFaceId[] Caps)? ReadStadiumEnd(BrepFaceId face, double wall,
        CancellationToken cancellationToken)
    {
        var rulings = new List<BrepEdgeId>();
        var walls = new List<BrepFaceId>();
        var caps = new List<BrepFaceId>();
        foreach (var edge in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var use = GetRadialEdgeUses(edge);
            if (use.Length != 2 || use[0].Face == use[1].Face)
                return null;
            var neighbor = use[0].Face == face ? use[1].Face : use[0].Face;
            if (IsAffineBooleanEdge(GetEdge(edge).Curve))
            {
                if (GetCylindricalOpeningWallCrossing(face, edge, wall, cancellationToken) is null)
                    return null;
                rulings.Add(edge);
                walls.Add(neighbor);
            }
            else
                caps.Add(neighbor);
        }
        return rulings.Count == 2 && caps.Count == 2 && walls[0] != walls[1] && caps[0] != caps[1] && !walls.Any(caps.Contains)
            ? ([.. rulings], [.. walls], [.. caps]) : null;
    }

    private Brep ShellStadiumOpening(StadiumOpening source, double wall, double tolerance, CancellationToken cancellationToken,
        ShellLineage? lineage)
    {
        var height = source.Height - 2 * wall;
        if (!(height > tolerance))
            throw new InvalidOperationException("The inward offset consumes the space between the stadium's end caps.");
        var radius = source.Radius - wall;
        var beyond = source.Length + 2 * source.Radius + tolerance;
        if (!double.IsFinite(beyond))
            throw new ArithmeticException("The continued wall exceeds the available coordinate range.");
        cancellationToken.ThrowIfCancellationRequested();
        var round = new Circle3d(Frame3d.Identity.Translate(new(0, 0, wall)), radius);
        var cavity = BrepPrimitives.CreateLinearSweep(
        [
            new LineSegment3d(new(0, -radius, wall), new(beyond, -radius, wall)).ToBSplineCurve(),
            new LineSegment3d(new(beyond, -radius, wall), new(beyond, radius, wall)).ToBSplineCurve(),
            new LineSegment3d(new(beyond, radius, wall), new(0, radius, wall)).ToBSplineCurve(),
            new CircularArc3d(round, Math.PI / 2, 3 * Math.PI / 2).ToBSplineCurve(),
        ], new(0, 0, 1), height, tolerance: tolerance);
        if (lineage is not null)
            lineage.ReadOpenBranchCells(this, ReadStadiumCavityOrigins(source, cavity, wall, radius, tolerance),
                trackTransverseImprints: true);
        return BooleanCore(this, cavity.Transform(Transform3d.FromFrame(source.Frame)), BrepBooleanOperation.Difference,
            tolerance, cancellationToken, lineage);
    }

    private SupportOffsetLineage ReadStadiumCavityOrigins(StadiumOpening source, Brep cavity, double wall, double radius,
        double tolerance)
    {
        var faces = new int[cavity.Faces.Length][];
        for (var i = 0; i < faces.Length; i++)
        {
            if (!cavity.TryGetFaceInteriorPoint(new(i), out var sample))
                throw new NotSupportedException("A stadium cavity face has no interior sample for history.");
            var p = sample.Point;
            faces[i] = Math.Abs(p.Z - wall) <= tolerance ? [source.Bottom.Index]
                : Math.Abs(p.Z - (source.Height - wall)) <= tolerance ? [source.Top.Index]
                : cavity.GetFace(new(i)).Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d ? [source.ClosedEnd.Index]
                : Math.Abs(p.Y + radius) <= tolerance ? [source.LowWall.Index]
                : Math.Abs(p.Y - radius) <= tolerance ? [source.HighWall.Index] : [];
        }
        var edges = new int[cavity.Edges.Length][];
        for (var i = 0; i < edges.Length; i++)
        {
            var sides = cavity.GetRadialEdgeUses(new(i));
            if (sides.Length != 2 || faces[sides[0].Face.Index] is not [var first] || faces[sides[1].Face.Index] is not [var second])
            {
                edges[i] = [];
                continue;
            }
            var matches = GetFaceEdgeIds(new(first)).Intersect(GetFaceEdgeIds(new(second))).Select(id => id.Index).ToArray();
            edges[i] = matches.Length == 1 ? matches : [];
        }
        var origins = new SupportOffsetLineage();
        origins.Set(faces, edges);
        return origins;
    }
}
