// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts phase-independent cap and wall certification in SolidCore's mesh_reconstruction/curves.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    internal static Brep? TryStraightExtrusion(FacetShellData mesh, FacetReconstructionAxis[] axes, double tolerance,
        CancellationToken cancellationToken) => TryExtrusion(mesh, axes, tolerance, cancellationToken) ??
        TryHintedDirections(mesh, mesh, axes, tolerance, [], cancellationToken);

    private static Brep? TryHintedDirections(FacetShellData mesh, FacetShellData source, FacetReconstructionAxis[] axes,
        double tolerance, Dictionary<(long, long, long), SectionCircle[]> hints, CancellationToken cancellationToken)
    {
        foreach (var candidate in axes.Take(16))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var axis = candidate.Direction;
            var key = (Round(axis.X), Round(axis.Y), Round(axis.Z));
            if (!hints.TryGetValue(key, out var models))
            {
                models = FindCircleHints(source, axis, tolerance, cancellationToken);
                hints.Add(key, models);
            }
            if (TryHintedExtrusion(mesh, axis, models, tolerance, cancellationToken) is { } body)
                return body;
        }
        return null;

        static long Round(double value) => (long)Math.Round(value * 1e6, MidpointRounding.AwayFromZero);
    }

    private static Brep? TryHintedExtrusion(FacetShellData mesh, Vector3d axis, SectionCircle[] models, double tolerance,
        CancellationToken cancellationToken)
    {
        if (models.Length == 0)
            return null;
        var size = FacetReconstructionInput.Size(mesh.Points);
        var epsilon = FacetReconstructionInput.WeldingTolerance(size, tolerance);
        var lo = double.PositiveInfinity;
        var hi = double.NegativeInfinity;
        foreach (var point in mesh.Points)
        {
            var h = point.OffsetFrom(default).Dot(axis);
            lo = Math.Min(lo, h);
            hi = Math.Max(hi, h);
        }
        if (hi - lo <= epsilon || !TrySectionFrame(axis.Scale(lo).AsPoint(), axis, out var frame))
            return null;
        var (heights, projected) = ProjectSection(mesh, axis, frame);
        var lower = ReadHintSection(mesh, heights, projected, lo, epsilon);
        var upper = ReadHintSection(mesh, heights, projected, hi, epsilon);
        if (lower is null || upper is null || lower.Length != upper.Length)
            return null;
        var sectionA = lower.Select(ring => FitWithCircleHints(ring, models, tolerance, epsilon)).ToArray();
        var sectionB = upper.Select(ring => FitWithCircleHints(ring, models, tolerance, epsilon)).ToArray();
        var loops = sectionA.Sum(loop => loop.Segments.Length) <= sectionB.Sum(loop => loop.Segments.Length) ? sectionA : sectionB;
        var segments = loops.SelectMany(loop => loop.Segments).ToArray();
        if (segments.Length > 128 || (long)mesh.Triangles.Length * segments.Length > 4_000_000)
            return null;
        var lowerMatched = MatchHintedCap(lower, loops, tolerance, cancellationToken);
        if (lowerMatched is null || MatchHintedCap(upper, loops, tolerance, cancellationToken) is null)
            return null;
        Span<Vector2d> wall = stackalloc Vector2d[3];
        foreach (var (a, b, c) in mesh.Triangles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (OnCap(a, lo) && OnCap(b, lo) && OnCap(c, lo) || OnCap(a, hi) && OnCap(b, hi) && OnCap(c, hi))
                continue;
            wall[0] = projected[a];
            wall[1] = projected[b];
            wall[2] = projected[c];
            if (!HasCertifiedWall(wall, segments, tolerance))
                return null;
        }
        return BuildCertifiedExtrusion(SignedMeshVolume(mesh), frame, hi - lo, size, epsilon, tolerance,
            lower.Select(SectionPolygon).ToArray(), lowerMatched, cancellationToken);

        bool OnCap(uint index, double level) => Math.Abs(heights[index] - level) <= 3 * epsilon;
    }

    private static PlanarProfileLoop[]? MatchHintedCap(Vector2d[][] rings, PlanarProfileLoop[] loops, double tolerance,
        CancellationToken cancellationToken)
    {
        var matched = new PlanarProfileLoop[rings.Length];
        var used = new bool[loops.Length];
        Span<Vector2d> chord = stackalloc Vector2d[2];
        for (var i = 0; i < rings.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ring = rings[i];
            var match = -1;
            for (var j = 0; j < loops.Length; j++)
            {
                var supported = true;
                var segments = loops[j].Segments.AsSpan();
                for (var k = 0; k < ring.Length; k++)
                {
                    chord[0] = ring[k];
                    chord[1] = ring[(k + 1) % ring.Length];
                    if (!HasCertifiedWall(chord, segments, tolerance))
                    {
                        supported = false;
                        break;
                    }
                }
                if (!supported)
                    continue;
                if (match >= 0 || used[j])
                    return null;
                match = j;
            }
            if (match < 0)
                return null;
            used[match] = true;
            matched[i] = loops[match];
        }
        return matched;
    }

    private static bool HasCertifiedWall(ReadOnlySpan<Vector2d> points, ReadOnlySpan<PlanarProfileSegment> segments, double tolerance)
    {
        foreach (var candidate in segments)
        {
            if (candidate is ProfileArc arc)
            {
                if (CertifyCircularWall(points, segments, arc, tolerance))
                    return true;
                continue;
            }
            if (candidate is not ProfileLine line)
                continue;
            var a = new Vector2d(line.Start.X, line.Start.Y);
            var b = new Vector2d(line.End.X, line.End.Y);
            var covers = true;
            foreach (var point in points)
            {
                if (SegmentDistance(a, b, point) <= tolerance)
                    continue;
                covers = false;
                break;
            }
            if (covers)
                return true;
        }
        return false;
    }

    private static bool CertifyCircularWall(ReadOnlySpan<Vector2d> points, ReadOnlySpan<PlanarProfileSegment> segments,
        ProfileArc arc, double tolerance)
    {
        var center = new Vector2d(arc.Center.X, arc.Center.Y);
        var distance = double.PositiveInfinity;
        for (var i = 0; i < points.Length; i++)
        {
            if ((points[i] - center).Length > arc.Radius + tolerance)
                return false;
            distance = Math.Min(distance, SegmentDistance(points[i], points[(i + 1) % points.Length], center));
        }
        if (distance < arc.Radius - tolerance)
            return false;
        if (points.Length == 3)
        {
            var first = (points[1] - points[0]).Cross(center - points[0]);
            var second = (points[2] - points[1]).Cross(center - points[1]);
            var third = (points[0] - points[2]).Cross(center - points[2]);
            if (Math.Abs(first) > 1e-14 && second * first > 0 && third * first > 0 && arc.Radius > tolerance)
                return false;
        }
        var covered = 0d;
        foreach (var candidate in segments)
            if (candidate is ProfileArc other && Math.Abs(other.Radius - arc.Radius) < 1e-8 &&
                other.Center.OffsetFrom(arc.Center).Length < 1e-8)
                covered += Math.Abs(other.SweepRadians);
        if (covered >= Math.Tau - 1e-8)
            return true;
        var angular = tolerance / Math.Max(arc.Radius, tolerance);
        var lower = double.PositiveInfinity;
        var upper = double.NegativeInfinity;
        foreach (var point in points)
        {
            var angle = PositiveTurn((Angle(point - center) - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians));
            var magnitude = Math.Abs(arc.SweepRadians);
            if (angle > Math.Tau - angular)
                angle -= Math.Tau;
            if (angle < -angular || angle > magnitude + angular)
                return false;
            var sample = center + new Vector2d(arc.Radius, 0).Rotate(arc.StartAngleRadians +
                Math.Clamp(angle, 0, magnitude) * Math.Sign(arc.SweepRadians));
            if ((sample - point).Length > tolerance)
                return false;
            lower = Math.Min(lower, angle);
            upper = Math.Max(upper, angle);
        }
        return upper - lower <= Math.PI / 6 + angular;
    }
}
