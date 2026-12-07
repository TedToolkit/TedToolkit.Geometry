// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts mitered analytic offsets and exact rim assembly in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct FootprintDisk(int Face, BrepEdgeId Rim, Point3d Point);

    private sealed record FootprintConic(Frame3d Frame, double BottomRadius, double TopRadius, double Height,
        int Wall, FootprintDisk Bottom, FootprintDisk Top);

    private FootprintConic? ReadFootprintConic(Vector3d normal, double tolerance)
    {
        if (_faces.Length != 3)
            return null;
        var wall = -1;
        var caps = new List<FootprintDisk>(2);
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return null;
            if (ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is not { } plane)
            {
                if (wall >= 0)
                    return null;
                wall = i;
                continue;
            }
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != 1 || loop.GetTrim(0).Edge is not { } rim ||
                GetEdge(rim) is not { StartVertex: { } start } edge || edge.EndVertex != start ||
                !plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var capNormal) || capNormal.Cross(normal).Length > 1e-12)
                return null;
            caps.Add(new(i, rim, GetVertex(start).Point));
        }
        // CapFootprintBranch appends the footprint cap last.
        if (wall < 0 || wall == _faces.Length - 1 || caps.Count != 2)
            return null;
        foreach (var (_, rim, _) in caps)
        {
            var uses = GetRadialEdgeUses(rim);
            if (uses.Length != 2 || uses[0].Face.Index != wall && uses[1].Face.Index != wall)
                return null;
        }

        var surface = _faces[wall].Surface;
        var support = surface.RecognizeAnalyticSupport(0);
        if (support is not (CylinderSurface3d or ConeSurface3d))
        {
            support = _faces[wall].SurfaceLabel switch
            {
                CylinderFaceLabel cylinder when cylinder.Radius > 0 => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
                ConeFaceLabel cone when cone.RadiusAtOrigin >= 0 =>
                    new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
                _ => null,
            };
            if (support is null || !surface.LiesOnAnalyticSupport(support))
                return null;
        }
        var axis = support is CylinderSurface3d tube ? tube.Frame : ((ConeSurface3d)support).Frame;
        if (axis.ZAxis.Cross(normal).Length > 1e-12)
            return null;
        var foot = caps[1].Point;
        var top = caps[0].Point;
        var height = top.OffsetFrom(foot).Dot(normal);
        var center = axis.Origin.Along(normal, foot.OffsetFrom(axis.Origin).Dot(normal));
        var radial = foot.OffsetFrom(center);
        if (!(height > tolerance) || !Frame3d.TryCreateFromStep(center, normal, radial, out var frame))
            return null;
        var r0 = support is CylinderSurface3d cylinderSupport ? cylinderSupport.Radius : radial.Length;
        var r1 = support is CylinderSurface3d ? r0 : top.OffsetFrom(center.Along(normal, height)).Length;
        return new(frame, r0, r1, height, wall, caps[1], caps[0]);
    }

    private static BranchCavity? BuildCurvedBranchCell(FootprintConic conic, DetachedBranch branch, PlanarCellSupport[] basePlanes,
        Point3d origin, double wall, double tolerance, double resolution)
    {
        var (frame, bottom, top, height, _, _, _) = conic;
        var attachment = branch.Attachment;
        var axis = frame.ZAxis;
        var slope = (top - bottom) / height;
        // Move the flank along its unit normal, then intersect it with the two displaced cap planes.
        var radialInset = wall * (double.Hypot(1, slope) + slope);
        var r0 = bottom - radialInset;
        var r1 = top - radialInset;
        if (r0 <= 0 && r1 <= 0)
        {
            if (slope > 0)
                throw new InvalidOperationException("The widening branch has no positive-radius inset cell.");
            return null;
        }
        var placed = frame.Translate(axis.Scale(-wall));
        if (r0 <= tolerance)
        {
            if (!(slope > 0))
                throw new NotSupportedException("The offset leaves a curved opening within modeling tolerance.");
            var apex = -r0 / slope;
            if (!(apex > wall + tolerance && height - apex > tolerance))
                throw new InvalidOperationException("The inset apex does not isolate a cavity above the attachment.");
            var detached = BrepPrimitives.CreateCone(placed.Translate(axis.Scale(apex)), 0, r1, height - apex)
                .WithTolerance(tolerance);
            return new(detached, BranchCavityKind.Detached, ReadOrigins(hasBottom: false, hasTop: true));
        }
        if (r1 <= 0)
        {
            height = -r0 / slope;
            r1 = 0;
        }
        var first = placed.Origin.OffsetFrom(origin);
        var last = first.Add(axis.Scale(height));
        foreach (var plane in basePlanes)
        {
            if (plane.IsCoincidentWith(attachment, resolution))
                continue;
            var component = plane.Normal.Cross(axis).Length;
            // The support value is affine in height, so the two end disks bound the full conic cell.
            var maximum = Math.Max(plane.Normal.Dot(first) + component * r0, plane.Normal.Dot(last) + component * r1);
            if (!(maximum < plane.Level - wall - resolution))
                throw new NotSupportedException("The curved branch cavity reaches a neighboring base wall.");
        }
        return new(BrepPrimitives.CreateCone(placed, r0, r1, height).WithTolerance(tolerance), BranchCavityKind.Circular,
            ReadOrigins(hasBottom: true, hasTop: r1 > 0));

        SupportOffsetLineage? ReadOrigins(bool hasBottom, bool hasTop)
        {
            if (branch.Origins is not { } source)
                return null;
            // CreateConicSolid emits the flank before its surviving disks and the rims before the seam.
            var faces = new List<int[]>(3);
            faces.Add([conic.Wall]);
            var edges = new List<int[]>(3);
            if (hasBottom)
            {
                faces.Add([conic.Bottom.Face]);
                edges.Add([conic.Bottom.Rim.Index]);
            }
            if (hasTop)
            {
                faces.Add([conic.Top.Face]);
                edges.Add([conic.Top.Rim.Index]);
            }
            var stock = branch.Body;
            var wallEdges = stock.GetLoop(stock._faces[conic.Wall].Loops[0]).Edges.ToArray();
            edges.Add([..wallEdges.Where(use => use.Edge != conic.Bottom.Rim && use.Edge != conic.Top.Rim)
                .Select(use => use.Edge.Index).Distinct()]);
            return new SupportOffsetLineage(faces.ToArray(), edges.ToArray()).From(source);
        }
    }

    private Brep JoinCircularBranch(Brep extension, PlanarCellSupport attachment, Point3d origin, double wall, double tolerance,
        double resolution, CancellationToken cancellationToken, SupportOffsetLineage? selection)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var roofSupport = attachment with { Level = attachment.Level - wall };
        var roofs = new List<BrepFaceId>(1);
        for (var i = 0; i < _faces.Length; i++)
            if (ReadRoundPlane(new(i), origin, tolerance) is { } candidate &&
                roofSupport.IsCoincidentWith(new(candidate.Normal, candidate.Level, false), 4 * resolution))
                roofs.Add(new(i));
        if (roofs.Count != 1)
            throw new NotSupportedException("The circular footprint needs one planar roof.");
        var roof = roofs[0];
        var pair = BrepStitcher.Compose([this, extension]);
        var disk = new BrepFaceId(_faces.Length + 1);
        var diskFace = pair.GetFace(disk);
        var rim = pair.GetLoop(diskFace.Loops[0]).GetTrim(0).Edge!.Value;
        var face = pair.GetFace(roof);
        var plane = ReadAxialCapPlane(face, tolerance, allowCapRoundoff: false) ??
            throw new NotSupportedException("The roof lacks an affine parameterization.");
        var uv = pair.ProjectControlBoundary(pair.GetEdge(rim), plane, face.Surface.ActiveSurfaceBounds, rim);
        // The extension's circle is counterclockwise about the roof's outward normal.
        var hole = new BrepLoop([new BrepEdgeUse(rim, !pair.ReadOutwardFaceUse(roof).IsReversed, uv)]);
        var faces = (BrepFace[])pair._faces.Clone();
        faces[roof.Index] = face.WithLoops([.. face.Loops, new(pair._loops.Length)]);
        var shell = Enumerable.Range(0, pair._faces.Length).Where(i => i != disk.Index)
            .Select(i => pair.ReadOutwardFaceUse(new(i))).ToArray();
        var joined = pair.CreateFootprintSolid(faces, [.. pair._loops, hole], shell, tolerance, selection);
        if (!joined.IsManifoldSolid || joined.CheckFaceLoops(roof, checkIntersections: true, cancellationToken).Length != 0)
            throw new InvalidOperationException("The circular footprint does not form a hole in the roof.");
        return joined;
    }
}
