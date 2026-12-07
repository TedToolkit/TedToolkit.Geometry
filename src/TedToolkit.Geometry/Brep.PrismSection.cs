// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts certificate, section, and equivalent in SolidCore's prism/measure.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>An enclosure of a certified prism's volume.</summary>
/// <param name="Lower">The lower bound in cubic model units.</param>
/// <param name="Upper">The upper bound in cubic model units.</param>
public readonly record struct PrismVolumeInterval(double Lower, double Upper);

/// <summary>The section and axial extent of a uniform prism.</summary>
/// <param name="LowerLevel">The lower cap height relative to the requested frame.</param>
/// <param name="UpperLevel">The upper cap height relative to the requested frame.</param>
/// <param name="Region">The section in the requested frame, with a counterclockwise outer loop and clockwise holes.</param>
/// <param name="Tolerance">The bound on the reported cap levels and frame conversion, in model units.</param>
/// <param name="Volume">The outward bounds on the volume.</param>
public sealed record BrepPrismSection(double LowerLevel, double UpperLevel, PlanarProfileRegion Region,
    double Tolerance, PrismVolumeInterval Volume);

public sealed partial class Brep
{
    private const double PrismRoundoff = 2.220446049250313e-16;
    private const int MaximumPrismFaces = 16_384;
    private const int MaximumPrismEdges = 65_536;
    private const int MaximumPrismSegments = 8192;

    /// <summary>Certifies a uniform prism along the requested frame normal from the body's current geometry.</summary>
    /// <param name="frame">The frame for reporting cap levels and the planar section.</param>
    /// <param name="section">The proved section on success.</param>
    /// <param name="cancellationToken">Cancels geometry and topology checks.</param>
    /// <returns>True only when both caps and all spanning walls meet the prism certificate.</returns>
    /// <remarks>The section must have a convex straight or circular outline and separated circular holes.
    /// The frame can be offset from the body if the result can be represented within the proof tolerance.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetPrismSection(Frame3d frame, [NotNullWhen(true)] out BrepPrismSection? section,
        CancellationToken cancellationToken = default)
    {
        section = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!frame.Origin.IsFinite || frame.CheckAxes() != FrameAxisIssues.None ||
            !CanReadPrismTopology() || GetPrismOrigin() is not { } origin)
            return false;
        try
        {
            var size = Math.Max(1, GetBounds(BrepBoundsMode.Tight, modelTolerance: 0).Size.Length);
            if (!double.IsFinite(size) || !Frame3d.TryReadOrthonormalAxes(origin, frame.XAxis, frame.YAxis, out var local))
                return false;
            var tolerance = size * 1e-10;
            if (ReadPrismCertificate(local, size, tolerance, cancellationToken) is not { } certificate)
                return false;

            var mapped = frame.ToLocal(origin);
            var shift = new Point2d(mapped.X, mapped.Y);
            var projectionError = 64 * PrismRoundoff * Math.Max(1, Length(frame.Origin) + Length(origin));
            var lower = certificate.Lower + mapped.Z;
            var upper = certificate.Upper + mapped.Z;
            var allowance = 2 * tolerance + projectionError +
                8 * PrismRoundoff * Math.Max(1, Math.Abs(certificate.Lower) + Math.Abs(certificate.Upper) + Math.Abs(mapped.Z));
            if (!(lower < upper && double.IsFinite(allowance) && double.IsFinite(lower) && double.IsFinite(upper)))
                return false;
            var outer = ShiftLoop(certificate.Region.Outer);
            var holes = certificate.Region.Holes.Select(ShiftLoop);
            section = new(lower, upper, new(outer, [.. holes]), allowance, certificate.Volume);
            return true;

            PlanarProfileLoop ShiftLoop(PlanarProfileLoop loop) => new([.. loop.Segments.Select(segment => segment switch
            {
                ProfileLine line => (PlanarProfileSegment)new ProfileLine(Shift(line.Start), Shift(line.End)),
                ProfileArc arc => arc with { Center = Shift(arc.Center) },
                _ => throw new NotSupportedException(),
            })]);

            Point2d Shift(Point2d p)
            {
                var error = projectionError + 8 * PrismRoundoff *
                    Math.Max(1, p.OffsetFrom(default).Length + shift.OffsetFrom(default).Length);
                var result = new Point2d(p.X + shift.X, p.Y + shift.Y);
                if (!(error <= tolerance && double.IsFinite(result.X) && double.IsFinite(result.Y)))
                    throw new ArithmeticException("The prism section does not fit the requested coordinate frame.");
                return result;
            }
        }
        catch (Exception e) when (IsPrismRefusal(e))
        {
            return false;
        }
    }

    /// <summary>Determines whether two bodies are provably the same uniform prism in model space.</summary>
    /// <param name="other">The second body, in the same model coordinates.</param>
    /// <param name="cancellationToken">Cancels axis and section comparisons.</param>
    /// <returns>True for matching certified prisms, false for proved differences, or null if no common axis is certified.</returns>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool? IsEquivalentPrism(Brep other, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        cancellationToken.ThrowIfCancellationRequested();
        if (!CanReadPrismTopology() || !other.CanReadPrismTopology() || GetPrismOrigin() is not { } origin ||
            GetEdgeVertexBoxSize() is not { } firstSize || other.GetEdgeVertexBoxSize() is not { } secondSize)
            return null;
        var size = Math.Max(firstSize, secondSize);
        var tolerance = size * 1e-10;
        var identityTolerance = size * 1e-7;
        var candidates = new List<Vector3d>(8);
        for (var i = 0; i < Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Frame3d support;
            try
            {
                if (!TryGetPrismPlane(Faces[i], out support, out _))
                    continue;
            }
            catch (Exception e) when (IsPrismRefusal(e))
            {
                continue;
            }
            var normal = support.ZAxis;
            if (!candidates.Any(axis => Math.Abs(axis.Dot(normal)) > 1 - 1e-12))
                candidates.Add(normal);
            if (candidates.Count == 8)
                break;
        }
        foreach (var normal in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                var frame = Frame3d.FromPlane(normal, 0).Translate(origin.OffsetFrom(default));
                var a = ReadPrismCertificate(frame, firstSize, tolerance, cancellationToken);
                if (a is null || other.ReadPrismCertificate(frame, secondSize, tolerance, cancellationToken) is not { } b)
                    continue;
                if (Math.Abs(a.Lower - b.Lower) > identityTolerance || Math.Abs(a.Upper - b.Upper) > identityTolerance)
                    return false;
                var work = 16_000_000;
                var same = MatchPrismRegions(a.Region, b.Region, identityTolerance, ref work);
                if (same != true)
                    return same;
                var delta = Math.Max(Math.Abs(a.Volume.Upper - b.Volume.Lower), Math.Abs(b.Volume.Upper - a.Volume.Lower));
                return delta <= 1e-5 * (1 + Math.Abs(a.Volume.Lower));
            }
            catch (Exception e) when (IsPrismRefusal(e))
            {
                // Another planar face may supply the common axis.
            }
        }
        return null;
    }

    private PrismCertificate? ReadPrismCertificate(Frame3d frame, double size, double tolerance, CancellationToken cancellationToken)
    {
        if (ReadPrismGeometry(frame, size, tolerance, cancellationToken) is not { } geometry)
            return null;
        var (lower, upper, region, loops, corridor, pairWork, _, _) = geometry;
        if (!HasSeparatedPrismMaterial(region, corridor * 16, ref pairWork))
            return null;

        var area = (Interval)0;
        var length = 0d;
        var count = 0;
        foreach (var loop in loops)
        {
            count += loop.Profile.Segments.Length;
            area += loop.Area;
            length += loop.Length;
        }
        if (count > MaximumPrismSegments)
            return null;
        var strip = 2 * length * corridor + 4 * Math.PI * count * corridor * corridor;
        var height = upper - lower;
        var heightError = 8 * tolerance;
        if (!(area.Low > strip && height > heightError))
            return null;
        var volume = (area + Interval.Outward(-strip, strip)) * Interval.Outward(height - heightError, height + heightError);
        if (!(volume.Low > 0 && volume.High - volume.Low <= .001))
            return null;
        return new(lower, upper, region, new(volume.Low, volume.High));
    }

    private PrismGeometry? ReadPrismGeometry(Frame3d frame, double size, double tolerance, CancellationToken cancellationToken)
    {
        PrismCap? top = null, bottom = null;
        var d = frame.ZAxis;
        var walls = new List<BrepFaceId>();
        var edgeUseCount = 0;
        for (var i = 0; i < Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = Faces[i];
            foreach (var loop in face.Loops)
            {
                var boundary = GetLoop(loop);
                edgeUseCount += boundary.TrimCount;
                if (edgeUseCount > MaximumPrismEdges || boundary.Edges.Length != boundary.TrimCount || boundary.Edges.IsEmpty)
                    return null;
            }
            var use = ReadOutwardFaceUse(id);
            if (!TryGetPrismPlane(face, out var plane, out var planeError) || Math.Abs(plane.ZAxis.Dot(d)) <= 1 - 1e-12)
            {
                walls.Add(id);
                continue;
            }
            if (plane.ZAxis.Cross(d).Length * size > tolerance ||
                GetPrismFaceHeights(face, frame, plane, tolerance, planeError) is not { } heights)
                return null;
            var upward = (plane.ZAxis.Dot(d) > 0) != use.IsReversed;
            var cap = new PrismCap(use, heights.First);
            if (upward)
            {
                if (top is not null)
                    return null;
                top = cap;
            }
            else
            {
                if (bottom is not null)
                    return null;
                bottom = cap;
            }
        }
        if (top is null || bottom is null || !(top.Level - bottom.Level > tolerance) || walls.Count == 0)
            return null;
        var reader = new PlanarProfileEdgeReader(frame, Tolerance);
        var a = ReadPrismCap(top, reader, tolerance, cancellationToken);
        var b = ReadPrismCap(bottom, reader, tolerance, cancellationToken);
        if (a is null || b is null)
            return null;
        var pairWork = 16_000_000;
        var upper = PrismRegion(a.Loops, reverse: false);
        var lower = PrismRegion(b.Loops, reverse: true);
        if (upper is null || lower is null || MatchPrismRegions(upper, lower, 8 * tolerance, ref pairWork) != true)
            return null;

        var corridor = tolerance * 16;
        var controls = 262_144;
        foreach (var wall in walls)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (CertifyPrismWall(GetFace(wall), frame, bottom.Level, top.Level, a.Edges, b.Edges,
                    reader, tolerance, ref controls, ref pairWork) is not { } error || error > 8 * tolerance)
                return null;
            corridor = Math.Max(corridor, tolerance * 16 + error);
        }
        return new(bottom.Level, top.Level, upper, a.Loops, corridor, pairWork, bottom.Use.Face, top.Use.Face);
    }

    private bool CanReadPrismTopology() => Faces.Length is > 0 and <= MaximumPrismFaces &&
        Edges.Length is > 0 and <= MaximumPrismEdges && IsManifoldSolid;

    private Point3d? GetPrismOrigin() => GetPrismEndpoints(Edges[0])?.Start;

    private double? GetEdgeVertexBoxSize()
    {
        if (Edges.IsEmpty || GetPrismEndpoints(Edges[0]) is not { } first)
            return null;
        var bounds = new Bounds3d(first.Start, first.End);
        foreach (var edge in Edges[1..])
        {
            if (GetPrismEndpoints(edge) is not { } points)
                return null;
            bounds = bounds.Include(points.Start).Include(points.End);
        }
        var size = bounds.Size.Length;
        return double.IsFinite(size) ? Math.Max(1, size) : null;
    }

    private (Point3d Start, Point3d End)? GetPrismEndpoints(BrepEdge edge) =>
        edge.StartVertex is { } a && edge.EndVertex is { } b ? (GetVertex(a).Point, GetVertex(b).Point) : null;

    private static bool TryGetPrismPlane(BrepFace face, out Frame3d support, out double resolution)
    {
        resolution = 0;
        if (face.Plane is { } plane)
            return Frame3d.TryCreate(plane.Origin, plane.AxisU, plane.AxisV, out support);
        if (AffineSurfaceChart.TryCreate(face.Surface, out var affine))
        {
            support = affine.Frame;
            resolution = affine.Resolution;
            return true;
        }
        support = default;
        return false;
    }

    private (double First, double Min, double Max)? GetPrismFaceHeights(BrepFace face, Frame3d frame,
        Frame3d? plane = null, double tolerance = 0, double planeError = 0)
    {
        var first = double.NaN;
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var loop in face.Loops)
        foreach (var use in GetLoop(loop).Edges)
        {
            if (GetPrismEndpoints(GetEdge(use.Edge)) is not { } points || !Read(points.Start) || !Read(points.End))
                return null;
        }
        return double.IsFinite(first) ? (first, min, max) : null;

        bool Read(Point3d point)
        {
            var level = frame.ToLocal(point).Z;
            if (!double.IsFinite(level))
                return false;
            if (double.IsNaN(first))
                first = level;
            min = Math.Min(min, level);
            max = Math.Max(max, level);
            if (plane is not { } support)
                return true;
            var delta = point.OffsetFrom(support.Origin);
            var n = support.ZAxis;
            var roundoff = 1024 * PrismRoundoff *
                (Math.Abs(delta.X * n.X) + Math.Abs(delta.Y * n.Y) + Math.Abs(delta.Z * n.Z) + delta.Length);
            return Math.Abs(delta.Dot(n)) + roundoff + planeError <= 2 * tolerance && Math.Abs(level - first) <= 2 * tolerance;
        }
    }

    private static bool IsPrismRefusal(Exception e) => e is ArithmeticException or ArgumentException or NotSupportedException;

    private static double Length(Point3d point) => point.OffsetFrom(default).Length;

    private sealed record PrismCap(BrepFaceUse Use, double Level);
    private sealed record PrismCertificate(double Lower, double Upper, PlanarProfileRegion Region, PrismVolumeInterval Volume);
    private sealed record PrismGeometry(double Lower, double Upper, PlanarProfileRegion Region, PrismLoop[] Loops, double Corridor,
        int PairWork, BrepFaceId LowerFace, BrepFaceId UpperFace);
}
