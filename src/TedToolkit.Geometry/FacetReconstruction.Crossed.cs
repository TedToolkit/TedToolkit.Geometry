// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified crossed-extrusion intersection in SolidCore's mesh_reconstruction/crossed.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private sealed record CrossedPrism(FacetExtrusionSection Section, PlanarProfileLoop[] Loops, PlanarProfileRegion[] Regions,
        ProfileArc[] Bores, Brep Body);
    private readonly record struct CrossedBoreAxis(Point3d Origin, Vector3d Direction);

    internal static Brep? TryCrossedExtrusions(FacetShellData mesh, FacetReconstructionAxis[] axes, double tolerance,
        CancellationToken cancellationToken)
    {
        var size = FacetReconstructionInput.Size(mesh.Points);
        var epsilon = FacetReconstructionInput.WeldingTolerance(size, tolerance);
        try
        {
            var prisms = ReadCrossedPrisms(mesh, axes, size, epsilon, tolerance, cancellationToken);
            if (prisms is null || prisms.Length < 2)
                return null;
            var count = prisms.Sum(prism => prism.Loops.Sum(loop => loop.Segments.Length));
            if ((mesh.Points.Length + (long)mesh.Triangles.Length) * count > MaximumWallChecks)
                return null;
            var alternate = Array.FindIndex(prisms, 1, prism => prism.Bores.Length > 0);
            foreach (var first in new[] { 0, alternate })
            {
                if (first < 0 || prisms[first].Regions is not [var region] ||
                    !IsConvexCrossedOutline(region.Outer, epsilon / Math.Max(size, 1)))
                    continue;
                if (first != 0)
                    (prisms[0], prisms[first]) = (prisms[first], prisms[0]);
                if (!CertifyCrossedBoundary(mesh, prisms, tolerance, epsilon, cancellationToken))
                    continue;
                var canAlign = CertifyCrossedBoundary(mesh, prisms, tolerance - epsilon, epsilon, cancellationToken);
                if (CutCrossedPrisms(prisms, size, canAlign ? epsilon : 0, cancellationToken) is not { } body ||
                    body.Faces.Length > MaximumAnalyticFaces)
                    continue;
                var measurements = FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000);
                var volume = body.GetVolume(1e-7);
                if (measurements.SignedVolume > 0 && double.IsFinite(volume) && volume > 0 &&
                    Math.Abs(volume - measurements.SignedVolume) <= measurements.Area * tolerance + epsilon * size * size)
                    return body.PromotePlanarSkinWalls(body.Faces.Length, 5e-7, out _, cancellationToken).WithCertifiedSweepSupports();
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }
        return null;
    }

    private static Brep? CutCrossedPrisms(CrossedPrism[] prisms, double size, double alignmentBudget,
        CancellationToken cancellationToken)
    {
        var body = prisms[0].Body;
        var firstFrame = prisms[0].Section.Frame;
        var axes = new List<CrossedBoreAxis>();
        foreach (var bore in prisms[0].Bores)
            axes.Add(new(firstFrame.ToWorld(new Point3d(bore.Center.X, bore.Center.Y, 0)), firstFrame.ZAxis));
        foreach (var prism in prisms.AsSpan(1))
        foreach (var bore in prism.Bores)
        {
            var frame = prism.Section.Frame;
            var center = frame.ToWorld(new Point3d(bore.Center.X, bore.Center.Y, -size));
            var aligned = AlignCrossedBore(center, frame.ZAxis, axes, alignmentBudget);
            var depth = prism.Section.Height + 2 * size;
            var cut = CutCrossedBore(body, frame, aligned, bore.Radius, depth, cancellationToken);
            if (cut is null && aligned != center)
            {
                aligned = center;
                cut = CutCrossedBore(body, frame, center, bore.Radius, depth, cancellationToken);
            }
            if (cut is null)
                return null;
            axes.Add(new(aligned, frame.ZAxis));
            body = cut;
        }
        return body;
    }

    private static Point3d AlignCrossedBore(Point3d center, Vector3d direction, List<CrossedBoreAxis> axes, double budget)
    {
        // End caps sampled as single-precision points can place truly intersecting axes on slightly different planes.
        var candidate = center;
        foreach (var earlier in axes)
        {
            if (Math.Abs(direction.Dot(earlier.Direction)) > 1e-8 ||
                !direction.Cross(earlier.Direction).TryNormalizeDirection(out var commonNormal))
                continue;
            var offset = earlier.Origin.OffsetFrom(candidate).Dot(commonNormal);
            if (Math.Abs(offset) > budget || Math.Abs(offset) <= 1e-12)
                continue;
            var moved = candidate.Along(commonNormal, offset);
            if (moved.OffsetFrom(center).Length <= budget)
                candidate = moved;
        }
        return candidate;
    }

    private static Brep? CutCrossedBore(Brep body, Frame3d frame, Point3d center, double radius, double depth,
        CancellationToken cancellationToken)
    {
        // Rephase a periodic tool when a seam through the wall intersection prevents UV trimming.
        ReadOnlySpan<double> phases = [Math.PI / 2, Math.PI / 4, 3 * Math.PI / 4, 0];
        foreach (var phase in phases)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (sin, cos) = Math.SinCos(phase);
            var x = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
            var y = frame.ZAxis.Cross(x);
            if (!Frame3d.TryCreate(center, x, y, out var toolFrame))
                return null;
            var tool = BrepPrimitives.CreateCylinder(toolFrame, radius, depth);
            try
            {
                var cut = Brep.Boolean(body, tool, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
                if (cut.IsManifoldSolid)
                    return cut;
            }
            catch (Exception error) when (error is NotSupportedException or InvalidOperationException)
            {
                // The same cylindrical surface in another periodic chart can admit the split.
            }
        }
        return null;
    }

    private static CrossedPrism[]? ReadCrossedPrisms(FacetShellData mesh, FacetReconstructionAxis[] axes, double size, double epsilon,
        double tolerance, CancellationToken cancellationToken)
    {
        var prisms = new List<CrossedPrism>();
        foreach (var candidate in axes.Take(16))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var axis = candidate.Direction;
            if (prisms.Any(prism => size * prism.Section.Frame.ZAxis.Cross(axis).Length <= 3 * epsilon) ||
                MatchSection(mesh, axis, epsilon, cancellationToken, requireStraightWalls: false) is not { } section)
                continue;
            var raw = section.Rings.Select(SectionPolygon).ToArray();
            var loops = section.Rings.Select(ring => FitSectionRing(ring, tolerance, epsilon)).ToArray();
            if (NestSection(raw, loops, epsilon, size, cancellationToken) is not { } regions)
                continue;
            var bores = new List<ProfileArc>();
            foreach (var region in regions)
            foreach (var hole in region.Holes)
            {
                if (hole.Segments is not [ProfileArc arc] || Math.Abs(arc.SweepRadians) < Math.Tau)
                    return null;
                bores.Add(arc);
            }
            var body = CreateSectionPrism(regions, section.Frame, section.Height, cancellationToken);
            if (body.IsManifoldSolid)
                prisms.Add(new(section, loops, regions, [.. bores], body));
        }
        return [.. prisms];
    }

    private static bool CertifyCrossedBoundary(FacetShellData mesh, CrossedPrism[] prisms, double tolerance, double epsilon,
        CancellationToken cancellationToken)
    {
        Span<Point3d> corners = stackalloc Point3d[3];
        foreach (var point in mesh.Points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var prism in prisms)
                if (!InsideCrossedPrism(prism, point, tolerance))
                    return false;
        }
        foreach (var (a, b, c) in mesh.Triangles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            corners[0] = mesh.Points[a];
            corners[1] = mesh.Points[b];
            corners[2] = mesh.Points[c];
            var onBoundary = IsCrossedBoundary(prisms[0], corners, tolerance, epsilon, wholePrism: true);
            for (var i = 1; !onBoundary && i < prisms.Length; i++)
                onBoundary = IsCrossedBoundary(prisms[i], corners, tolerance, epsilon, wholePrism: false);
            if (!onBoundary)
                return false;
            foreach (var prism in prisms)
                if (!ClearsCrossedBores(prism, corners, tolerance))
                    return false;
        }
        return true;
    }

    private static bool InsideCrossedPrism(CrossedPrism prism, Point3d point, double tolerance)
    {
        var local = prism.Section.Frame.ToLocal(point);
        if (local.Z < -tolerance || local.Z > prism.Section.Height + tolerance)
            return false;
        var contained = false;
        var planar = new Vector2d(local.X, local.Y);
        foreach (var loop in prism.Loops)
        {
            if (loop.Segments.Any(segment => DistanceFromProfileSegment(segment, planar) <= tolerance))
                return true;
            if (loop.Contains(new(local.X, local.Y)) is not { } inside)
                return false;
            contained ^= inside;
        }
        return contained;
    }

    private static bool IsCrossedBoundary(CrossedPrism prism, ReadOnlySpan<Point3d> corners, double tolerance, double epsilon,
        bool wholePrism)
    {
        Span<Vector2d> projected = stackalloc Vector2d[3];
        var lower = true;
        var upper = true;
        var within = true;
        for (var i = 0; i < corners.Length; i++)
        {
            var local = prism.Section.Frame.ToLocal(corners[i]);
            var h = local.Z;
            lower &= Math.Abs(h) <= epsilon;
            upper &= Math.Abs(h - prism.Section.Height) <= epsilon;
            within &= h >= -tolerance && h <= prism.Section.Height + tolerance;
            projected[i] = new(local.X, local.Y);
        }
        if (wholePrism && (lower || upper))
            return true;
        if (!within)
            return false;
        if (wholePrism)
        {
            foreach (var loop in prism.Loops)
                if (HasCertifiedWall(projected, loop.Segments.AsSpan(), tolerance))
                    return true;
        }
        else
        {
            foreach (var region in prism.Regions)
            foreach (var hole in region.Holes)
                if (HasCertifiedWall(projected, hole.Segments.AsSpan(), tolerance))
                    return true;
        }
        return false;
    }

    private static bool ClearsCrossedBores(CrossedPrism prism, ReadOnlySpan<Point3d> corners, double tolerance)
    {
        if (prism.Bores.Length == 0)
            return true;
        Span<Vector2d> points = stackalloc Vector2d[3];
        for (var i = 0; i < points.Length; i++)
        {
            var local = prism.Section.Frame.ToLocal(corners[i]);
            points[i] = new(local.X, local.Y);
        }
        foreach (var bore in prism.Bores)
            if (DistanceToProjectedTriangle(points[0], points[1], points[2], new(bore.Center.X, bore.Center.Y)) < bore.Radius - tolerance)
                return false;
        return true;
    }

    private static double DistanceToProjectedTriangle(Vector2d a, Vector2d b, Vector2d c, Vector2d point)
    {
        var first = (b - a).Cross(point - a);
        var second = (c - b).Cross(point - b);
        var third = (a - c).Cross(point - c);
        return first >= 0 && second >= 0 && third >= 0 || first <= 0 && second <= 0 && third <= 0
            ? 0
            : Math.Min(SegmentDistance(a, b, point), Math.Min(SegmentDistance(b, c, point), SegmentDistance(c, a, point)));
    }

    private static double DistanceFromProfileSegment(PlanarProfileSegment segment, Vector2d point)
    {
        if (segment is ProfileLine line)
            return SegmentDistance(new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y), point);
        if (segment is not ProfileArc arc)
            return double.PositiveInfinity;
        var center = new Vector2d(arc.Center.X, arc.Center.Y);
        var offset = point - center;
        var sign = Math.Sign(arc.SweepRadians);
        var angle = PositiveTurn((Angle(offset) - arc.StartAngleRadians) * sign);
        if (angle <= Math.Abs(arc.SweepRadians))
            return Math.Abs(offset.Length - arc.Radius);
        var a = point - new Vector2d(arc.Start.X, arc.Start.Y);
        var b = point - new Vector2d(arc.End.X, arc.End.Y);
        return Math.Min(a.Length, b.Length);
    }

    private static bool IsConvexCrossedOutline(PlanarProfileLoop outline, double straight)
    {
        var ends = new List<(Vector2d First, Vector2d Last, double Turn)>();
        foreach (var segment in outline.Segments)
        {
            if (segment is ProfileLine line && line.End.OffsetFrom(line.Start).TryUnitize(out var axis))
                ends.Add((axis, axis, 0));
            else if (segment is ProfileArc arc)
            {
                var start = new Vector2d(0, Math.Sign(arc.SweepRadians)).Rotate(arc.StartAngleRadians);
                ends.Add((start, start.Rotate(arc.SweepRadians), arc.SweepRadians));
            }
            else
                return false;
        }
        var turns = ends.Select(end => end.Turn).ToList();
        for (var i = 0; i < ends.Count; i++)
        {
            var before = ends[i].Last;
            var after = ends[(i + 1) % ends.Count].First;
            var turn = Math.Atan2(before.Cross(after), before.Dot(after));
            if (Math.Abs(turn) >= Math.PI - straight)
                return false;
            if (Math.Abs(turn) > straight)
                turns.Add(turn);
        }
        var oneWay = turns.All(turn => turn >= 0) || turns.All(turn => turn <= 0);
        return oneWay && Math.Abs(Math.Abs(turns.Sum()) - Math.Tau) <= straight * (turns.Count + ends.Count);
    }
}
