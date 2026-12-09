// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex, square-wall support-ring admission in solidcore/src/blend/blend_corner/tight_corner.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct TightBoxStock(Frame3d Frame, Vector3d Size, double CornerRadius, CylinderFaceLabel[] CylinderLabels);

    internal Brep? TryRoundTightConvexBox(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance, CancellationToken cancellationToken)
    {
        if (rounds.Length != 8 || _faces.Length != 10 || _edges.Length != 24 || _vertices.Length != 16 ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue || face.Tolerance != 0 ||
                face.ScrewSweepDefinition is not null || face.ProceduralSweep is not null || face.ProceduralBlend is not null ||
                face.DraftedSurface is not null) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || edge.Tolerance != 0 || edge.CurveLabel is not null || edge.RayTraversalIsReversed) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue || vertex.Tolerance != 0))
            return null;
        var radius = rounds[0].Radius;
        var selection = new HashSet<BrepEdgeId>();
        foreach (var round in rounds)
            if (round.Radius != radius || !selection.Add(round.Edge))
                return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (!TryReadTightConvexBox(selection, radius, tolerance, cancellationToken, out var stock) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        var result = BrepPrimitives.CreateTightConvexRoundedBox(stock.Size, stock.CornerRadius, radius, Tolerance)
            .Transform(Transform3d.FromFrame(stock.Frame), preserveTolerances: true);
        if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (18, 36, 20))
            return null;
        for (var corner = 0; corner < stock.CylinderLabels.Length; corner++)
        {
            // The builder emits the bottom cap followed by the vertical rounds and walls in corner order.
            var index = 1 + 2 * corner;
            var face = result._faces[index];
            var label = stock.CylinderLabels[corner];
            if (face.SurfaceLabel is not CylinderFaceLabel ||
                !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
                return null;
            result._faces[index] = face.WithSurfaceLabel(label);
        }
        cancellationToken.ThrowIfCancellationRequested();
        return result.IsManifoldSolid && result.GetMaterialCensus() == (1, 0) &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;
    }

    private bool TryReadTightConvexBox(HashSet<BrepEdgeId> selection, double radius, double tolerance,
        CancellationToken cancellationToken, out TightBoxStock stock)
    {
        stock = default;
        var origin = _vertices[0].Point;
        var scale = _vertices.Max(vertex => vertex.Point.OffsetFrom(origin).MaximumMagnitude);
        var extent = Math.Max(scale, _vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var resolution = CertifiedGeometry.Gamma(512) * extent;
        if (!(scale > 0 && resolution > 0 && resolution <= tolerance / 8))
            return false;
        var angular = resolution / scale;

        var planes = new List<(BrepFaceId Id, RoundSupport Support)>(6);
        var cylinders = new List<(BrepFaceId Id, CylinderFaceLabel Label)>(4);
        BrepFaceId? top = null;
        Vector3d normal = default;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            var id = new BrepFaceId(i);
            if (face.SurfaceLabel is CylinderFaceLabel cylinder)
            {
                if (!(cylinder.Radius > resolution && double.IsFinite(cylinder.Radius)) ||
                    !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                    return false;
                cylinders.Add((id, cylinder));
                continue;
            }
            if (face.SurfaceLabel is not null || ReadRoundPlane(id, origin, tolerance) is not { } plane)
                return false;
            planes.Add((id, plane));
            if (!selection.SetEquals(GetFaceEdgeIds(id)))
                continue;
            if (top.HasValue)
                return false;
            top = id;
            normal = plane.Normal;
        }
        if (top is not { } cap || planes.Count != 6 || cylinders.Count != 4)
            return false;

        var xHint = default(Vector3d);
        foreach (var (_, plane) in planes)
        {
            if (Math.Abs(plane.Normal.Dot(normal)) > angular)
                continue;
            xHint = plane.Normal.Scale(-1);
            break;
        }
        if (xHint == default || !Frame3d.TryCreateFromStep(origin, normal, xHint, out var axes))
            return false;

        // Two support planes locate each axis interval. Keep the face IDs for the edge incidence proof.
        Span<double> levels = stackalloc double[6];
        Span<BrepFaceId> planarFaces = stackalloc BrepFaceId[6];
        var seenPlanes = 0;
        foreach (var (id, plane) in planes)
        {
            var direction = axes.ToLocal(plane.Normal);
            var slot = ReadTightBoxPlaneSlot(direction, angular);
            if (slot < 0 || (seenPlanes & (1 << slot)) != 0)
                return false;
            seenPlanes |= 1 << slot;
            levels[slot] = (slot & 1) == 0 ? -plane.Level : plane.Level;
            planarFaces[slot] = id;
        }
        if (planarFaces[5] != cap || !Frame3d.TryCreateFromStep(axes.ToWorld(new Point3d(levels[0], levels[2], levels[4])),
                axes.ZAxis, axes.XAxis, out var frame))
            return false;
        var size = new Vector3d(levels[1] - levels[0], levels[3] - levels[2], levels[5] - levels[4]);
        var cornerRadius = cylinders[0].Label.Radius;
        if (!(radius - cornerRadius > resolution && size.X - 2 * radius > resolution && size.Y - 2 * radius > resolution &&
            size.Z - radius > resolution))
            return false;

        Span<BrepFaceId> roundFaces = stackalloc BrepFaceId[4];
        var cylinderLabels = new CylinderFaceLabel[4];
        var seenCorners = 0;
        foreach (var (id, label) in cylinders)
        {
            var center = frame.ToLocal(label.Frame.Origin);
            var x = ReadTightBoxCornerSide(center.X, cornerRadius, size.X - cornerRadius, resolution);
            var y = ReadTightBoxCornerSide(center.Y, cornerRadius, size.Y - cornerRadius, resolution);
            if (x < 0 || y < 0 || Math.Abs(label.Radius - cornerRadius) > resolution ||
                label.Frame.ZAxis.Cross(frame.ZAxis).Length > angular)
                return false;
            var corner = y == 0 ? x : 3 - x;
            if ((seenCorners & (1 << corner)) != 0)
                return false;
            seenCorners |= 1 << corner;
            roundFaces[corner] = id;
            cylinderLabels[corner] = label;
        }
        stock = new(frame, size, cornerRadius, cylinderLabels);
        return HasTightBoxIncidence(stock, planarFaces, roundFaces, resolution, cancellationToken);
    }

    private static int ReadTightBoxPlaneSlot(Vector3d normal, double angular)
    {
        if (double.Hypot(normal.Y, normal.Z) <= angular)
            return normal.X < 0 ? 0 : 1;
        if (double.Hypot(normal.X, normal.Z) <= angular)
            return normal.Y < 0 ? 2 : 3;
        if (double.Hypot(normal.X, normal.Y) > angular)
            return -1;
        return normal.Z < 0 ? 4 : 5;
    }

    private static int ReadTightBoxCornerSide(double value, double low, double high, double resolution) =>
        Math.Abs(value - low) <= resolution ? 0 : Math.Abs(value - high) <= resolution ? 1 : -1;

    private bool HasTightBoxIncidence(TightBoxStock stock, ReadOnlySpan<BrepFaceId> planes, ReadOnlySpan<BrepFaceId> cylinders,
        double resolution, CancellationToken cancellationToken)
    {
        var (frame, size, r, _) = stock;
        var (length, width, height) = size;
        ReadOnlySpan<Point2d> rim =
        [new(0, r), new(r, 0), new(length - r, 0), new(length, r),
         new(length, width - r), new(length - r, width), new(r, width), new(0, width - r)];
        ReadOnlySpan<Point2d> corners = [default, new(length, 0), new(length, width), new(0, width)];
        ReadOnlySpan<int> sides = [2, 1, 3, 0];
        Span<int> sites = stackalloc int[16];
        var seenSites = 0;
        for (var i = 0; i < _vertices.Length; i++)
        {
            var local = frame.ToLocal(_vertices[i].Point);
            var layer = ReadTightBoxCornerSide(local.Z, 0, height, resolution);
            if (layer < 0)
                return false;
            var position = -1;
            for (var j = 0; j < rim.Length; j++)
            {
                if (double.Hypot(local.X - rim[j].X, local.Y - rim[j].Y) <= resolution)
                {
                    position = j;
                    break;
                }
            }
            if (position < 0)
                return false;
            var site = position + 8 * layer;
            if ((seenSites & (1 << site)) != 0)
                return false;
            seenSites |= 1 << site;
            sites[i] = site;
        }

        var seenEdges = new HashSet<(int, int)>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !(edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right).OffsetFrom(_vertices[start.Index].Point).Length <= resolution) ||
                !(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(_vertices[end.Index].Point).Length <= resolution))
                return false;
            var a = Math.Min(sites[start.Index], sites[end.Index]);
            var b = Math.Max(sites[start.Index], sites[end.Index]);
            if (a == b || !seenEdges.Add((a, b)))
                return false;

            BrepFaceId first, second;
            if (b - a == 8)
            {
                var corner = a / 2;
                var side = (a & 1) == 0 ? (corner + 3) % 4 : corner;
                first = planes[sides[side]];
                second = cylinders[corner];
                if (!IsAffineBooleanEdge(edge.Curve))
                    return false;
            }
            else
            {
                var layer = a / 8;
                if (layer != b / 8 || b - a is not (1 or 7))
                    return false;
                var position = (b - a == 7 ? b : a) % 8;
                var corner = position / 2;
                first = planes[4 + layer];
                if ((position & 1) == 0)
                {
                    second = cylinders[corner];
                    var firstContact = rim[position];
                    var sharp = corners[corner];
                    var secondContact = rim[position + 1];
                    var z = layer * height;
                    var canonical = new BSplineCurve(2,
                        [frame.ToWorld(new Point3d(firstContact.X, firstContact.Y, z)), frame.ToWorld(new Point3d(sharp.X, sharp.Y, z)),
                         frame.ToWorld(new Point3d(secondContact.X, secondContact.Y, z))], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
                    if (!edge.Curve.TryBoundCorrespondenceGap(edge.Interval, canonical, new(0, 1), out var gap,
                            reverseSecond: sites[start.Index] != a, cancellationToken: cancellationToken) || gap > 8 * resolution)
                        return false;
                }
                else
                {
                    second = planes[sides[corner]];
                    if (!IsAffineBooleanEdge(edge.Curve))
                        return false;
                }
            }
            var edgeId = new BrepEdgeId(i);
            var uses = GetRadialEdgeUses(edgeId);
            if (uses.Length != 2 || !((uses[0].Face == first && uses[1].Face == second) ||
                (uses[0].Face == second && uses[1].Face == first)))
                return false;
            if (!TryBoundEdgeTrimGap(edgeId, 8 * resolution, out _, cancellationToken))
                return false;
        }
        return true;
    }
}
