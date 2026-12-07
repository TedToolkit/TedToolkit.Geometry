// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the plate geometry in SolidCore's prism/gusset.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Plate dimensions in model units, including the two support legs and the offset along their joint.</summary>
public readonly record struct GussetDimensions(double FirstLeg, double SecondLeg, double Thickness,
    double Relief = 0, double Clip = 0, double JointOffset = 0);

/// <summary>The side of the joint plane occupied by the plate's thickness.</summary>
public enum GussetPlacement
{
    /// <summary>Half the thickness on each side.</summary>
    Center,
    /// <summary>The full thickness on the positive side.</summary>
    Positive,
    /// <summary>The full thickness on the negative side.</summary>
    Negative,
}

/// <summary>The outcome of measuring or preparing a gusset plate.</summary>
public enum GussetError
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>Support frames or placement coefficients are invalid.</summary>
    InvalidFrames,
    /// <summary>The given faces do not share a support plane.</summary>
    NonCoplanarFaces,
    /// <summary>The support loops are empty, open, or cannot be measured.</summary>
    InvalidBoundary,
    /// <summary>The support contains no material.</summary>
    NoMaterial,
    /// <summary>The supplied support exceeds a face, loop, or segment limit.</summary>
    LimitExceeded,
    /// <summary>The plate dimensions, relief, clipping, or placement are invalid.</summary>
    InvalidDimensions,
    /// <summary>The support planes cannot define a usable joint direction.</summary>
    ParallelSupports,
    /// <summary>The supports have insufficient overlap along the joint.</summary>
    NoCommonSpan,
    /// <summary>The joint origin lies beyond the model coordinate limit.</summary>
    CoordinateLimit,
    /// <summary>The plate cannot form a usable outline.</summary>
    InvalidOutline,
    /// <summary>The planar material operation could not be resolved.</summary>
    PlanarBoolean,
    /// <summary>The indicated contact strip extends beyond the support's material.</summary>
    UncoveredContact,
}

/// <summary>The author and source support frames, their coordinate maps, and the planar tolerance.</summary>
public readonly record struct GussetSupportFrames3d(Frame3d Plane, Frame3d Source, Transform3d ToSource, Transform3d ToAuthor,
    double Tolerance);

/// <summary>Exact trimmed material on one support in its source frame.</summary>
public sealed class GussetSupport3d
{
    private GussetSupport3d(GussetSupportFrames3d frames, ImmutableArray<PlanarProfileRegion> regions) =>
        (Frames, Regions) = (frames, regions);

    /// <summary>Gets the placed support and source frames.</summary>
    public GussetSupportFrames3d Frames { get; }

    /// <summary>Gets the trimmed material in source coordinates, including holes.</summary>
    public ImmutableArray<PlanarProfileRegion> Regions { get; }

    /// <summary>Validates and stores the frame data and already reconstructed support regions.</summary>
    public static GussetError Create(GussetSupportFrames3d frames, ImmutableArray<PlanarProfileRegion> regions, out GussetSupport3d? support)
    {
        support = null;
        if (!HasFiniteFrames(frames))
            return GussetError.InvalidFrames;
        if (regions.IsDefaultOrEmpty)
            return GussetError.NoMaterial;
        if (regions.Any(region => region is null))
            return GussetError.InvalidBoundary;
        support = new(frames, regions);
        return GussetError.None;
    }

    internal static bool HasFiniteFrames(GussetSupportFrames3d frames) =>
        frames.Tolerance > 0 && double.IsFinite(frames.Tolerance) &&
        IsFinite(frames.Plane) && IsFinite(frames.Source) && IsFinite(frames.ToSource) && IsFinite(frames.ToAuthor);

    private static bool IsFinite(Frame3d frame) =>
        frame.Origin.IsFinite && frame.XAxis.IsFinite && frame.YAxis.IsFinite;

    private static bool IsFinite(Transform3d transform)
    {
        Span<double> elements = stackalloc double[16];
        transform.CopyRowVectorMatrixTo(elements);
        foreach (var element in elements)
            if (!double.IsFinite(element))
                return false;
        return true;
    }
}

/// <summary>A required strip in one support's source plane and its permitted uncovered area.</summary>
public readonly record struct GussetContactStrip(PlanarProfileRegion Region, double MaximumUncoveredArea);

/// <summary>The exact plate outline, extrusion interval, and required strips on both supports.</summary>
public sealed record GussetGeometryPlan(Frame3d Plane, PlanarProfileRegion Profile, double Start, double End,
    GussetContactStrip FirstContact, GussetContactStrip SecondContact);

/// <summary>Measures exact support geometry and constructs gusset plate outlines.</summary>
public static partial class GussetGeometry3d
{
    /// <summary>Checks whether two face frames describe one plane within the size-scaled tolerance.</summary>
    public static bool ShareSupportPlane(Frame3d first, Frame3d candidate, double size, double tolerance)
    {
        var normal = first.ZAxis;
        var tilt = candidate.ZAxis.Cross(normal).Length * double.MaxNumber(size, 1);
        var offset = Math.Abs(candidate.Origin.OffsetFrom(first.Origin).Dot(normal));
        return double.IsFinite(tilt) && tilt <= tolerance && offset <= tolerance;
    }

    /// <summary>Projects a stored support point onto the current exact plane.</summary>
    public static Point3d ProjectSupportPoint(Frame3d plane, Point3d point) =>
        new Plane3d(plane.Origin, plane.ZAxis).ProjectPoint(point);

    /// <summary>Chains the supplied pieces, preserving the first segment and reversing others when needed.</summary>
    /// <remarks>A join or closure may differ by at most ten times the planar tolerance.</remarks>
    public static bool TryChain(ReadOnlySpan<PlanarProfileSegment> pieces, double tolerance, [NotNullWhen(true)] out PlanarProfileLoop? loop)
    {
        loop = null;
        if (pieces.IsEmpty || pieces.Length > PlanarProfileLoop.MaximumSegmentCount ||
            !(tolerance >= 0 && double.IsFinite(10 * tolerance)))
            return false;
        var close = 10 * tolerance;
        var remaining = new List<PlanarProfileSegment>(pieces[1..].ToArray());
        var ordered = ImmutableArray.CreateBuilder<PlanarProfileSegment>(pieces.Length);
        var first = pieces[0];
        if (first is null || !first.Start.IsFinite || !first.End.IsFinite)
            return false;
        ordered.Add(first);
        while (remaining.Count > 0)
        {
            var end = ordered[^1].End;
            var index = remaining.FindIndex(piece => piece is not null &&
                (piece.Start.OffsetFrom(end).Length <= close || piece.End.OffsetFrom(end).Length <= close));
            if (index < 0)
                return false;
            var chosen = remaining[index];
            remaining[index] = remaining[^1];
            remaining.RemoveAt(remaining.Count - 1);
            ordered.Add(chosen.Start.OffsetFrom(end).Length <= close ? chosen : chosen.Reverse());
        }
        if (!(first.Start.OffsetFrom(ordered[^1].End).Length <= close))
            return false;
        loop = new(ordered.MoveToImmutable());
        return true;
    }

    /// <summary>Returns the boundary with counterclockwise orientation and preserves its exact curves.</summary>
    public static PlanarProfileLoop AsCounterClockwise(PlanarProfileLoop loop) =>
        loop.GetSignedArea().Value >= 0 ? loop : loop.Reverse();

    /// <summary>Sums the support's material areas, subtracting holes regardless of their winding.</summary>
    public static double GetMaterialArea(ReadOnlySpan<PlanarProfileRegion> regions)
    {
        var total = 0d;
        foreach (var region in regions)
        {
            var area = Math.Abs(region.Outer.GetSignedArea().Value);
            if (!region.Holes.IsDefaultOrEmpty)
                foreach (var hole in region.Holes)
                    area -= Math.Abs(hole.GetSignedArea().Value);
            total += area;
        }
        return total;
    }

    /// <summary>Builds the plate outline and the two strips that must be covered by the selected supports.</summary>
    public static GussetError GetPlan(GussetSupport3d first, GussetSupport3d second, GussetDimensions dimensions,
        GussetPlacement placement, out GussetGeometryPlan? plan)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        plan = null;
        var (leg1, leg2, thickness, relief, clip, offset) = dimensions;
        if (!ValidSize(leg1) || !ValidSize(leg2) || !ValidSize(thickness) ||
            !(relief >= 0 && clip >= 0 && relief + clip < Math.Min(leg1, leg2) && Math.Abs(offset) <= 1e6) ||
            placement is < GussetPlacement.Center or > GussetPlacement.Negative)
            return GussetError.InvalidDimensions;

        var a = first.Frames.Plane;
        var b = second.Frames.Plane;
        var n1 = a.ZAxis;
        var n2 = b.ZAxis;
        var dot = n1.Dot(n2);
        var denominator = 1 - dot * dot;
        if (!(denominator >= 1e-8 && double.IsFinite(denominator)) ||
            !TryUnit(n1.Cross(n2), out var along) || !TryUnit(n2.Subtract(n1.Scale(dot)), out var u) ||
            !TryUnit(n1.Subtract(n2.Scale(dot)), out var v))
            return GussetError.ParallelSupports;
        var h1 = a.Origin.OffsetFrom(default).Dot(n1);
        var h2 = b.Origin.OffsetFrom(default).Dot(n2);
        var joint = n1.Scale((h1 - dot * h2) / denominator).Add(n2.Scale((h2 - dot * h1) / denominator));
        if (!TryGetSupportExtent(first, along, out var minA, out var maxA) ||
            !TryGetSupportExtent(second, along, out var minB, out var maxB))
            return GussetError.InvalidBoundary;
        var low = Math.Max(minA, minB);
        var high = Math.Min(maxA, maxB);
        if (high - low < .01)
            return GussetError.NoCommonSpan;
        var origin = joint.Add(along.Scale((low + high) * .5 - joint.Dot(along) + offset)).AsPoint();
        if (!origin.IsFinite || origin.OffsetFrom(default).Length > 1e9)
            return GussetError.CoordinateLimit;

        var (start, end) = placement switch
        {
            GussetPlacement.Positive => (0, thickness),
            GussetPlacement.Negative => (-thickness, 0),
            _ => (-thickness * .5, thickness * .5),
        };
        if (!TryUnit(u.Cross(along.Cross(u)), out var normal) || !TryUnit(normal.Cross(u), out var y) ||
            !Frame3d.TryReadOrthonormalAxes(origin, u, y, out var frame))
            return GussetError.InvalidOutline;

        var firstTip = u.Scale(leg1);
        var secondTip = v.Scale(leg2);
        var edge = secondTip.Subtract(firstTip);
        var length = edge.Length;
        if (!(length > 2 * clip))
            return GussetError.InvalidOutline;
        var outline = new List<Vector3d>(6) { u.Scale(relief) };
        if (clip > 0)
        {
            var cut = edge.Scale(clip / length);
            outline.Add(firstTip.Subtract(u.Scale(clip)));
            outline.Add(firstTip.Add(cut));
            outline.Add(secondTip.Subtract(cut));
            outline.Add(secondTip.Subtract(v.Scale(clip)));
        }
        else
        {
            outline.Add(firstTip);
            outline.Add(secondTip);
        }
        if (relief > 0)
            outline.Add(v.Scale(relief));

        try
        {
            var plate = Polygon(outline.AsEnumerable().Reverse().Select(point => new Point2d(point.Dot(u), point.Dot(y))).ToArray());
            if (plate.Outer.GetSignedArea().Value < 1e-6)
                return GussetError.InvalidOutline;
            var firstContact = MakeContact(first.Frames, origin, u, along, relief, leg1 - clip, start, end);
            var secondContact = MakeContact(second.Frames, origin, v, along, relief, leg2 - clip, start, end);
            plan = new(frame, plate, start, end, firstContact, secondContact);
            return GussetError.None;
        }
        catch (ArgumentException)
        {
            return GussetError.InvalidOutline;
        }
    }

    private static GussetContactStrip MakeContact(GussetSupportFrames3d frames, Point3d origin, Vector3d leg, Vector3d joint,
        double from, double to, double start, double end)
    {
        Point2d At(double distance, double level)
        {
            var point = frames.Source.ToLocal(frames.ToSource.Transform(origin.Along(leg, distance).Along(joint, level)));
            return new(point.X, point.Y);
        }
        var region = Polygon([At(from, start), At(to, start), At(to, end), At(from, end)]);
        return new(region, (to - from) * (end - start) * 1e-6 + 1e-8);
    }

    private static PlanarProfileRegion Polygon(ReadOnlySpan<Point2d> points)
    {
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(points.Length);
        for (var i = 0; i < points.Length; i++)
            segments.Add(new ProfileLine(points[i], points[(i + 1) % points.Length]));
        return new(AsCounterClockwise(new(segments.MoveToImmutable())), []);
    }

    private static bool ValidSize(double value) => value is >= .01 and <= 1e6;

    private static bool TryUnit(Vector3d direction, out Vector3d unit)
    {
        unit = default;
        var length = Math.Sqrt(direction.LengthSquared);
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = direction.Divide(length);
        return true;
    }
}
