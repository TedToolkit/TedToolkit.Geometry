using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts portable planar profiles while retaining segment types and traversal.</summary>
public static class PlanarProfileConverter
{
    /// <summary>Copies a portable segment into kernel profile geometry.</summary>
    /// <param name="segment">The serialized line, arc, conic or Bézier.</param>
    /// <returns>The segment in its authored traversal order.</returns>
    /// <exception cref="ArgumentException">The segment has an invalid or unsupported definition.</exception>
    public static PlanarProfileSegment ToKernel(ProfileSegmentRecord segment)
    {
        ArgumentNullException.ThrowIfNull(segment);
        return segment switch
        {
            ProfileLineRecord line => new ProfileLine(Read(line.Start), Read(line.End)),
            ProfileArcRecord arc => new ProfileArc(Read(arc.Center), arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
            ProfileConicRecord conic => new ProfileConic(Read(conic.Start), Read(conic.Apex), Read(conic.End), conic.Weight),
            ProfileBezierRecord bezier when !bezier.Controls.IsDefault && bezier.Controls.Length is >= 2 and <= 10 =>
                new ProfileBezier([.. bezier.Controls.Select(Read)]),
            _ => throw new ArgumentException("The portable profile segment has an invalid definition.", nameof(segment)),
        };
    }

    /// <summary>Copies a portable loop into kernel profile geometry.</summary>
    /// <param name="loop">The serialized boundary in traversal order.</param>
    /// <returns>The ordered geometric boundary.</returns>
    /// <exception cref="ArgumentException">The loop exceeds the segment limit or contains an invalid segment definition.</exception>
    public static PlanarProfileLoop ToKernel(PlanarProfileLoopRecord loop)
    {
        ArgumentNullException.ThrowIfNull(loop);
        if (loop.Segments.IsDefaultOrEmpty)
            return new([]);
        if (loop.Segments.Length > PlanarProfileLoop.MaximumSegmentCount)
            throw new ArgumentException("The portable profile exceeds the segment limit.", nameof(loop));
        var result = ImmutableArray.CreateBuilder<PlanarProfileSegment>(loop.Segments.Length);
        foreach (var segment in loop.Segments)
            result.Add(ToKernel(segment));
        return new(result.MoveToImmutable());
    }

    /// <summary>Copies a portable region into kernel profile geometry.</summary>
    /// <param name="region">The outer loop and its ordered holes.</param>
    /// <returns>The region in kernel form.</returns>
    /// <inheritdoc cref="ToKernel(PlanarProfileLoopRecord)" path="/exception"/>
    public static PlanarProfileRegion ToKernel(PlanarProfileRegionRecord region)
    {
        ArgumentNullException.ThrowIfNull(region);
        return new(ToKernel(region.Outer), region.Holes.IsDefaultOrEmpty ? [] : [.. region.Holes.Select(ToKernel)]);
    }

    /// <summary>Copies a kernel boundary into its portable representation.</summary>
    /// <param name="loop">The geometric loop to copy.</param>
    /// <returns>The portable boundary with the same segment order.</returns>
    public static PlanarProfileLoopRecord ToRecord(PlanarProfileLoop loop)
    {
        ArgumentNullException.ThrowIfNull(loop);
        var segments = ImmutableArray.CreateBuilder<ProfileSegmentRecord>(loop.Segments.Length);
        foreach (var segment in loop.Segments)
            segments.Add(ToRecord(segment));
        return new(segments.MoveToImmutable());
    }

    /// <summary>Copies a kernel segment to its original portable definition.</summary>
    /// <exception cref="ArgumentException">The kernel segment kind is unsupported.</exception>
    public static ProfileSegmentRecord ToRecord(PlanarProfileSegment segment) => segment switch
    {
        ProfileLine line => new ProfileLineRecord(Write(line.Start), Write(line.End)),
        ProfileArc arc => new ProfileArcRecord(Write(arc.Center), arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
        ProfileConic conic => new ProfileConicRecord(Write(conic.Start), Write(conic.Apex), Write(conic.End), conic.Weight),
        ProfileBezier bezier => new ProfileBezierRecord([.. bezier.Controls.Select(Write)]),
        _ => throw new ArgumentException("The kernel profile segment is unsupported.", nameof(segment)),
    };

    /// <summary>Copies a planar curve piece while retaining authored points, knots and weights.</summary>
    /// <exception cref="ArgumentException">The kernel piece kind is unsupported.</exception>
    public static PlanarCurvePieceRecord ToRecord(PlanarCurvePiece piece) => piece switch
    {
        PlanarCurvePiece.Segment segment => new PlanarCurvePieceRecord.Segment(ToRecord(segment.Geometry)),
        PlanarCurvePiece.Point point => new PlanarCurvePieceRecord.Point(Write(point.Position)),
        PlanarCurvePiece.Circle circle => new PlanarCurvePieceRecord.Circle(Write(circle.Center), circle.Radius),
        PlanarCurvePiece.Arc arc => new PlanarCurvePieceRecord.Arc(Write(arc.Center), Write(arc.Start), Write(arc.End)),
        PlanarCurvePiece.Ellipse ellipse => new PlanarCurvePieceRecord.Ellipse(Write(ellipse.Center), Write(ellipse.MajorEnd),
            ellipse.MinorRadius),
        PlanarCurvePiece.Spline spline => new PlanarCurvePieceRecord.Spline(spline.Degree,
            spline.Knots.IsDefault ? [] : spline.Knots, spline.Controls.IsDefaultOrEmpty ? [] : [.. spline.Controls.Select(Write)],
            spline.Weights.IsDefault ? [] : spline.Weights)
        {
            UsesFitPoints = spline.UsesFitPoints,
            IsPeriodic = spline.IsPeriodic,
        },
        _ => throw new ArgumentException("The planar piece is unsupported.", nameof(piece)),
    };

    /// <summary>Copies a portable planar curve piece with its traversal and spline metadata.</summary>
    /// <exception cref="ArgumentException">The portable definition is unsupported.</exception>
    public static PlanarCurvePiece ToKernel(PlanarCurvePieceRecord piece) => piece switch
    {
        PlanarCurvePieceRecord.Segment segment => new PlanarCurvePiece.Segment(ToKernel(segment.Geometry)),
        PlanarCurvePieceRecord.Point point => new PlanarCurvePiece.Point(Read(point.Position)),
        PlanarCurvePieceRecord.Circle circle => new PlanarCurvePiece.Circle(Read(circle.Center), circle.Radius),
        PlanarCurvePieceRecord.Arc arc => new PlanarCurvePiece.Arc(Read(arc.Center), Read(arc.Start), Read(arc.End)),
        PlanarCurvePieceRecord.Ellipse ellipse => new PlanarCurvePiece.Ellipse(Read(ellipse.Center), Read(ellipse.MajorEnd),
            ellipse.MinorRadius),
        PlanarCurvePieceRecord.Spline spline => new PlanarCurvePiece.Spline(spline.Degree,
            spline.Knots.IsDefault ? [] : spline.Knots, spline.Controls.IsDefaultOrEmpty ? [] : [.. spline.Controls.Select(Read)],
            spline.Weights.IsDefault ? [] : spline.Weights)
        {
            UsesFitPoints = spline.UsesFitPoints,
            IsPeriodic = spline.IsPeriodic,
        },
        _ => throw new ArgumentException("The planar piece is unsupported.", nameof(piece)),
    };

    /// <summary>Copies an oriented kernel region into its portable representation.</summary>
    /// <param name="region">The geometric outer loop and its ordered holes.</param>
    /// <returns>The portable region.</returns>
    public static PlanarProfileRegionRecord ToRecord(PlanarProfileRegion region)
    {
        ArgumentNullException.ThrowIfNull(region);
        return new(ToRecord(region.Outer), region.Holes.IsDefaultOrEmpty ? [] : [.. region.Holes.Select(ToRecord)]);
    }

    private static Point2d Read(Coordinate2 point) => new(point.X, point.Y);
    private static Coordinate2 Write(Point2d point) => new(point.X, point.Y);
}
