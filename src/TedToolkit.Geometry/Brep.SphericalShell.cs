// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the capped sphere cases in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record SphericalCapShell(Frame3d Frame, double Radius, double Level, BrepFaceId Disk, BrepFaceId Dome,
        BrepEdgeId Rim, BrepEdgeId Seam);

    private SphericalCapShell? ReadShellSphericalCap(double tolerance)
    {
        if (_faces.Length != 2 || _edges.Length != 2 || _vertices.Length != 2 ||
            _faces.Any(face => face.Loops.Length != 1 || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.MassAttribute.HasValue) ||
            _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var diskId = GetLoop(_faces[0].Loops[0]).TrimCount == 1 ? new BrepFaceId(0) : new BrepFaceId(1);
        var domeId = new BrepFaceId(1 - diskId.Index);
        var disk = GetFace(diskId);
        var dome = GetFace(domeId);
        var diskLoop = GetLoop(disk.Loops[0]);
        var domeLoop = GetLoop(dome.Loops[0]);
        if (diskLoop.TrimCount != 1 || diskLoop.GetTrim(0).Edge is not { } rimId ||
            domeLoop.TrimCount != 4 || domeLoop.Edges.Length != 3 ||
            ReadAxialCapPlane(disk, tolerance, allowCapRoundoff: true) is not { } plane ||
            dome.Surface.RecognizeAnalyticSupport(0) is not SphereSurface3d sphere)
            return null;
        var rim = GetEdge(rimId);
        var seam = new BrepEdgeId(1 - rimId.Index);
        var meridian = GetEdge(seam);
        if (rim.StartVertex is not { } join || rim.EndVertex != join ||
            meridian.StartVertex is not { } start || meridian.EndVertex is not { } end ||
            start == end || start != join && end != join)
            return null;
        var pole = start == join ? end : start;
        var center = sphere.Frame.Origin;
        var toPole = GetVertex(pole).Point.OffsetFrom(center);
        var limit = tolerance / 64;
        if (Math.Abs(toPole.Length - sphere.Radius) > limit || !toPole.TryNormalizeDirection(out var axis) ||
            !plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal) || normal.Cross(axis).Length > 1e-12)
            return null;

        var level = plane.Origin.OffsetFrom(center).Dot(axis);
        var capCenter = center.Along(axis, level);
        var ratio = level / sphere.Radius;
        var radius = sphere.Radius * Math.Sqrt((1 - ratio) * (1 + ratio));
        if (!(radius > tolerance) || ReadBooleanSpline(rim.Curve, rim.Interval) is not { } curve ||
            !curve.TryReadOffsetCircle(limit, out var circle, out var sweep) || sweep != Math.Tau ||
            Math.Abs(circle.Radius - radius) > limit || circle.Center.OffsetFrom(capCenter).Length > limit)
            return null;
        var radial = GetVertex(join).Point.OffsetFrom(capCenter);
        return Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ?
            new(frame, sphere.Radius, level, diskId, domeId, rimId, seam) : null;
    }

    private static Brep ShellSphericalCap(SphericalCapShell body, bool[] open, double thickness, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        var (frame, radius, level, disk, dome, _, _) = body;
        var diskOpen = open[disk.Index];
        var domeOpen = open[dome.Index];
        var movedRadius = domeOpen ? radius : radius + thickness;
        var movedLevel = diskOpen ? level : level - thickness;
        if (!(movedRadius > tolerance && movedLevel < movedRadius - tolerance))
            throw new InvalidOperationException("The offset leaves no spherical cell.");
        if (movedLevel <= -movedRadius + tolerance)
            throw new NotSupportedException("The displaced plane reaches the opposite pole of the sphere.");
        if (!double.IsFinite(movedRadius) || !double.IsFinite(movedLevel) ||
            (!domeOpen && movedRadius == radius) || (!diskOpen && movedLevel == level))
            throw new ArithmeticException("The spherical wall is below coordinate resolution.");

        var outerRadius = thickness > 0 ? movedRadius : radius;
        var innerRadius = thickness > 0 ? radius : movedRadius;
        lineage?.ReadSphericalCap(body, diskOpen, domeOpen);
        if (diskOpen)
            return BrepPrimitives.CreateOpenSphericalWall(frame, outerRadius, innerRadius, level, tolerance);
        var outerLevel = Math.Min(level, movedLevel);
        var innerLevel = Math.Max(level, movedLevel);
        if (domeOpen)
            return BrepPrimitives.CreateSphericalBandCell(frame, radius, outerLevel, innerLevel, tolerance);
        var outer = BrepPrimitives.CreateSphericalCapCell(frame, outerRadius, outerLevel, tolerance);
        var inner = BrepPrimitives.CreateSphericalCapCell(frame, innerRadius, innerLevel, tolerance);
        var pair = BrepStitcher.Compose([outer, inner]);
        return BuildNestedWall(pair, [new(new(0), false), new(new(1), false)],
            [[new(new(2), true), new(new(3), true)]], tolerance, cancellationToken);
    }
}
