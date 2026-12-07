// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/section.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Why tooth geometry cannot define a profile section.</summary>
public enum ToothSectionRefusal
{
    /// <summary>The outline includes a sampled curve that still needs fitting.</summary>
    CurveNotFitted,
    /// <summary>The authored spline is invalid for section conversion.</summary>
    InvalidSpline,
    /// <summary>The requested spline reduction tolerance is too fine for the scale of the input.</summary>
    ToleranceTooFine,
    /// <summary>The distance bound for degree reduction could not be proved.</summary>
    UnprovedSpline,
    /// <summary>A tooth-space corner has a nonfinite angle.</summary>
    NonfiniteCorner,
    /// <summary>The two tooth corners lie on the same ray from the axis.</summary>
    CoincidentCornerAngles,
}

/// <summary>The geometric check that prevented construction of a tooth profile section.</summary>
public sealed class ToothSectionException : InvalidOperationException
{
    internal ToothSectionException(ToothSectionRefusal reason, double reachedBound = double.PositiveInfinity, Exception? inner = null)
        : base($"The tooth profile section could not be built ({reason}).", inner) => (Reason, ReachedBound) = (reason, reachedBound);

    /// <summary>The check that failed.</summary>
    public ToothSectionRefusal Reason { get; }

    /// <summary>The last upper distance bound when degree reduction could not be proved.</summary>
    public double ReachedBound { get; }
}

/// <summary>Maps an authored tooth piece to its segments and features in the entire loop.</summary>
/// <param name="IsTop">Whether the piece lies on the outline's outer circle.</param>
/// <param name="Role">The original piece's role.</param>
/// <param name="MiddleAngleRadians">The angle of the arc midpoint for a top, or the tooth rotation for other pieces.</param>
/// <param name="CornerAngleRadians">The angle of a free-form start point on the outer circle, when present.</param>
/// <param name="FirstSegment">The zero-based index of the first segment.</param>
/// <param name="SegmentCount">How many segments came from this piece, including zero for a suppressed feature.</param>
public readonly record struct ToothProfileLoopPiece(bool IsTop, ToothOutlineRole Role, double MiddleAngleRadians,
    double? CornerAngleRadians, int FirstSegment, int SegmentCount);

/// <summary>The ordered segments, intra-curve joints and piece mapping of a whole tooth outline.</summary>
public sealed record ToothProfileLoop(ImmutableArray<PlanarProfileSegment> Segments, ImmutableArray<Point2d> Joints,
    ImmutableArray<ToothProfileLoopPiece> Pieces);

/// <summary>A planar tooth-space section with a circular outer closure.</summary>
/// <param name="Segments">The floor followed by three closure segments.</param>
/// <param name="FloorSpans">The number of segments produced by each original floor piece.</param>
/// <param name="Joints">The positions where Bézier segments of a single floor spline meet.</param>
public sealed record ToothRadialSection(ImmutableArray<PlanarProfileSegment> Segments, ImmutableArray<int> FloorSpans,
    ImmutableArray<Point2d> Joints);

/// <summary>The planar section of the cutter where the tooth-space depth starts to diminish.</summary>
/// <param name="Segments">The floor followed by the two walls and the square top in traversal order.</param>
/// <param name="FloorSpans">The number of segments produced by each original floor piece.</param>
/// <param name="Joints">The positions where Bézier segments of a single floor spline meet.</param>
/// <param name="MiddleAngleRadians">The angle of the space's centreline from positive X.</param>
/// <param name="LocalBefore">The preceding tooth corner with the centreline rotated to positive X.</param>
/// <param name="LocalAfter">The following tooth corner with the centreline rotated to positive X.</param>
/// <param name="AxisOrigin">A point on the cutter's axis, in the original profile coordinates.</param>
/// <param name="AxisDirection">The cutter axis direction perpendicular to the space's centreline.</param>
public sealed record ToothCutterSection(ImmutableArray<PlanarProfileSegment> Segments, ImmutableArray<int> FloorSpans,
    ImmutableArray<Point2d> Joints, double MiddleAngleRadians, Point2d LocalBefore, Point2d LocalAfter, Point2d AxisOrigin,
    Vector2d AxisDirection);

/// <summary>Converts tooth outlines and spaces to profiles suitable for sweeping into tools.</summary>
public static class ToothProfileSections
{
    /// <summary>The smallest angle at which a tooth space needs a radial rather than a cutter section.</summary>
    public const double CutterWidthLimitRadians = 170 * Math.PI / 180;

    /// <summary>Finds the index of the tooth whose top is nearest a reference angle.</summary>
    /// <remarks>Half-pitch ties round away from tooth zero before wrapping. An empty count or unresolvable angle gives zero.</remarks>
    public static int FindToothAt(int toothCount, double toothZeroAngleRadians, double angleRadians)
    {
        if (toothCount <= 0)
            return 0;
        var pitch = Math.Tau / toothCount;
        var index = ToothOutline.PositiveModulo(Math.Round((angleRadians - toothZeroAngleRadians) / pitch, MidpointRounding.AwayFromZero), toothCount);
        return double.IsFinite(index) ? Math.Min((int)index, toothCount - 1) : 0;
    }

    /// <summary>Converts a checked whole tooth outline to one directed profile loop.</summary>
    public static ToothProfileLoop CreateLoop(this ToothOutline outline, double rotationRadians = 0)
    {
        ArgumentNullException.ThrowIfNull(outline);
        return CreateLoop(outline.ToothCount, outline.PitchAngle, [.. outline.ToothPieces.Select(piece => new ToothSectionPiece(piece))],
            outline.MaximumRadius, rotationRadians, outline.Tolerance);
    }

    /// <summary>Converts and repeats an authored tooth with the supplied pitch and rotation.</summary>
    /// <param name="toothCount">The number of repeats from 1 through 2,000.</param>
    /// <param name="pitchRadians">The angle between successive repeats.</param>
    /// <param name="tooth">The directed pieces making up one repeat.</param>
    /// <param name="topRadius">The radius used to identify tooth tops and free-form corners on them.</param>
    /// <param name="rotationRadians">The rotation applied to all repeats about the profile origin.</param>
    /// <param name="tolerance">The allowed distance when reducing a high-degree spline.</param>
    public static ToothProfileLoop CreateLoop(int toothCount, double pitchRadians, ReadOnlySpan<ToothSectionPiece> tooth,
        double topRadius, double rotationRadians, double tolerance)
    {
        if (toothCount is < 1 or > ToothOutline.MaximumTeeth)
            throw new ArgumentOutOfRangeException(nameof(toothCount));
        var sections = new List<PlanarProfileSegment>();
        var jointTemplate = new List<Point2d>();
        var template = new List<ToothProfileLoopPiece>();
        foreach (var piece in tooth)
        {
            var first = sections.Count;
            var arc = piece.Arc;
            var isTop = arc is not null && Radius(arc.Center) <= 1e-9 * (1 + topRadius) &&
                Math.Abs(arc.Radius - topRadius) <= 1e-6 * (1 + topRadius) && Math.Abs(arc.Sweep) > 1e-12;
            piece.Append(sections, jointTemplate, tolerance);
            double? corner = null;
            if (first < sections.Count && sections[first] is ProfileConic or ProfileBezier)
            {
                var start = sections[first].Start;
                if (Math.Abs(Radius(start) - topRadius) <= 1e-6 * (1 + topRadius))
                    corner = Math.Atan2(start.Y, start.X);
            }
            template.Add(new(isTop, piece.Role, isTop ? arc!.StartAngle + .5 * arc.Sweep : 0, corner, first, sections.Count - first));
        }
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>();
        var pieces = ImmutableArray.CreateBuilder<ToothProfileLoopPiece>();
        var joints = ImmutableArray.CreateBuilder<Point2d>();
        for (var i = 0; i < toothCount; i++)
        {
            var angle = rotationRadians + pitchRadians * i;
            var (sine, cosine) = Math.SinCos(angle);
            var start = segments.Count;
            foreach (var section in sections)
                segments.Add(RotateSegment(section, sine, cosine));
            foreach (var piece in template)
                pieces.Add(piece with { FirstSegment = start + piece.FirstSegment, MiddleAngleRadians = piece.MiddleAngleRadians + angle,
                    CornerAngleRadians = piece.CornerAngleRadians + angle });
            foreach (var point in jointTemplate)
                joints.Add(ToothOutline.Rotate(point, sine, cosine));
        }
        return new(segments.ToImmutable(), joints.ToImmutable(), pieces.ToImmutable());
    }

    /// <summary>Closes a checked tooth-space floor using radial walls and an outer circle.</summary>
    public static ToothRadialSection CreateRadialSection(this ToothSpaceSection space, double outerRadius, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(space);
        return CreateRadialSection([.. space.Floor.Select(piece => new ToothSectionPiece(piece))], space.EndCorner, space.StartCorner,
            outerRadius, tolerance);
    }

    /// <summary>Closes an authored floor that runs from the following tooth corner to the preceding one.</summary>
    public static ToothRadialSection CreateRadialSection(ReadOnlySpan<ToothSectionPiece> floor, Point2d before, Point2d after,
        double outerRadius, double tolerance)
    {
        var (start, width) = SpaceWidth(before, after);
        if (!(outerRadius > Math.Max(Radius(before), Radius(after)) && outerRadius <= ToothOutline.MaximumLength))
            throw new ArgumentOutOfRangeException(nameof(outerRadius));
        var (segments, spans, joints) = CreateFloor(floor, tolerance);
        var rim = new ProfileArc(default, outerRadius, start, width);
        segments.Add(new ProfileLine(before, rim.Start));
        segments.Add(rim);
        segments.Add(new ProfileLine(rim.End, after));
        return new([.. segments], spans, joints);
    }

    /// <summary>Closes a checked tooth-space floor with the walls of its cutter.</summary>
    /// <returns>Null when the space reaches the cutter width limit.</returns>
    public static ToothCutterSection? CreateCutterSection(this ToothSpaceSection space, double rootRadius, double cutterRadius,
        double outerReach, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(space);
        return CreateCutterSection([.. space.Floor.Select(piece => new ToothSectionPiece(piece))], space.EndCorner, space.StartCorner,
            rootRadius, cutterRadius, outerReach, tolerance);
    }

    /// <summary>Closes an authored floor with walls parallel to the centreline and a top normal to it.</summary>
    /// <returns>Null when the angle between the preceding and following corners reaches the cutter width limit.</returns>
    public static ToothCutterSection? CreateCutterSection(ReadOnlySpan<ToothSectionPiece> floor, Point2d before, Point2d after,
        double rootRadius, double cutterRadius, double outerReach, double tolerance)
    {
        var (start, width) = SpaceWidth(before, after);
        if (width >= CutterWidthLimitRadians)
            return null;
        var middle = start + .5 * width;
        var (sine, cosine) = Math.SinCos(middle);
        var radial = new Vector2d(cosine, sine);
        var highBefore = Raise(before);
        var highAfter = Raise(after);
        var (segments, spans, joints) = CreateFloor(floor, tolerance);
        segments.Add(new ProfileLine(before, highBefore));
        segments.Add(new ProfileLine(highBefore, highAfter));
        segments.Add(new ProfileLine(highAfter, after));
        var axis = new Point2d().Along(radial, rootRadius + cutterRadius);
        return new([.. segments], spans, joints, middle, ToothOutline.Rotate(before, -sine, cosine),
            ToothOutline.Rotate(after, -sine, cosine), axis, new(-sine, cosine));

        Point2d Raise(Point2d point) => point.Along(radial, outerReach - radial.Dot(point.OffsetFrom(default)));
    }

    private static (List<PlanarProfileSegment> Segments, ImmutableArray<int> Spans, ImmutableArray<Point2d> Joints) CreateFloor(
        ReadOnlySpan<ToothSectionPiece> floor, double tolerance)
    {
        var segments = new List<PlanarProfileSegment>();
        var joints = new List<Point2d>();
        var spans = ImmutableArray.CreateBuilder<int>(floor.Length);
        foreach (var piece in floor)
        {
            var first = segments.Count;
            piece.Append(segments, joints, tolerance);
            spans.Add(segments.Count - first);
        }
        return (segments, spans.MoveToImmutable(), [.. joints]);
    }

    private static (double Start, double Width) SpaceWidth(Point2d before, Point2d after)
    {
        var start = Math.Atan2(before.Y, before.X);
        var width = ToothOutline.PositiveModulo(Math.Atan2(after.Y, after.X) - start, Math.Tau);
        if (!(double.IsFinite(start) && double.IsFinite(width)))
            throw new ToothSectionException(ToothSectionRefusal.NonfiniteCorner);
        if (!(width > 0))
            throw new ToothSectionException(ToothSectionRefusal.CoincidentCornerAngles);
        return (start, width);
    }

    private static double Radius(Point2d point) => double.Hypot(point.X, point.Y);

    private static PlanarProfileSegment RotateSegment(PlanarProfileSegment segment, double sine, double cosine)
    {
        return segment switch
        {
            ProfileLine line => new ProfileLine(Move(line.Start), Move(line.End)),
            ProfileArc arc => arc with { Center = Move(arc.Center), StartAngleRadians = arc.StartAngleRadians + Math.Atan2(sine, cosine) },
            ProfileConic conic => new ProfileConic(Move(conic.First), Move(conic.Apex), Move(conic.Last), conic.Weight),
            ProfileBezier bezier => new ProfileBezier([.. bezier.Controls.Select(Move)]),
            _ => throw new InvalidOperationException("The tooth profile contains an unsupported segment."),
        };

        Point2d Move(Point2d point) => ToothOutline.Rotate(point, sine, cosine);
    }
}
