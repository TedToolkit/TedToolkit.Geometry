using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts portable hatch records into kernel geometry.</summary>
public static class HatchConverter
{
    /// <summary>Validates the pattern and copies its families in order.</summary>
    /// <inheritdoc cref="HatchPatternRecord.Validate" path="/exception"/>
    public static ImmutableArray<HatchLineFamily> ToKernel(HatchPatternRecord pattern)
    {
        ArgumentNullException.ThrowIfNull(pattern);
        pattern.Validate();
        return [.. pattern.Families.Select(ReadFamily)];
    }

    internal static ImmutableArray<HatchLineFamily> ReadLineFamilies(ReadOnlySpan<HatchFamilyRecord> records)
    {
        if (records.Length > PlanarHatching.MaximumFamilyCount)
            throw new ArgumentException("At most 64 line families can be clipped at once.", nameof(records));
        var families = ImmutableArray.CreateBuilder<HatchLineFamily>(records.Length);
        foreach (var family in records)
        {
            ArgumentNullException.ThrowIfNull(family);
            family.Validate();
            families.Add(ReadFamily(family));
        }
        return families.MoveToImmutable();
    }

    internal static PlanarProfileRegion ReadProfileRegion(PlanarProfileRegionRecord region)
    {
        ArgumentNullException.ThrowIfNull(region);
        ArgumentNullException.ThrowIfNull(region.Outer);
        var holes = region.Holes.IsDefault ? [] : region.Holes;
        var circular = !region.Outer.Segments.IsDefaultOrEmpty && region.Outer.Segments[0] is ProfileArcRecord;
        if (circular && holes.Length > 1)
            throw new ArgumentException("A circular hatch region supports at most one concentric hole.", nameof(region));
        if (holes.Length > HatchLimits.MaximumPieces / 3)
            throw new InvalidOperationException("The stored hatch region exceeds the boundary piece limit.");
        var pieces = SegmentCount(region.Outer);
        if (pieces > HatchLimits.MaximumPieces)
            throw new InvalidOperationException("The stored hatch region exceeds the boundary piece limit.");
        foreach (var hole in holes)
        {
            ArgumentNullException.ThrowIfNull(hole);
            var count = SegmentCount(hole);
            if (count > HatchLimits.MaximumPieces - pieces)
                throw new InvalidOperationException("The stored hatch region exceeds the boundary piece limit.");
            pieces += count;
        }
        return PlanarProfileConverter.ToKernel(region);

        static int SegmentCount(PlanarProfileLoopRecord loop) => loop.Segments.IsDefault ? 0 : loop.Segments.Length;
    }

    internal static HatchMarkRecord WriteMark(HatchMark mark) => mark.Kind switch
    {
        HatchMarkKind.Line => new HatchMarkRecord.Line(WritePoint(mark.Start), WritePoint(mark.End)),
        HatchMarkKind.Dot => new HatchMarkRecord.Dot(WritePoint(mark.Start)),
        _ => throw new ArgumentException("The hatch mark kind is unsupported.", nameof(mark)),
    };

    /// <summary>Copies the boundary definition for kernel validation and clipping.</summary>
    /// <exception cref="ArgumentException">The region shape is unsupported.</exception>
    /// <exception cref="InvalidOperationException">The size exceeds the boundary piece limit.</exception>
    public static HatchRegion ToKernel(HatchRegionRecord region)
    {
        ArgumentNullException.ThrowIfNull(region);
        return region switch
        {
            CircularHatchRegionRecord circle => new CircularHatchRegion(ToPoint(circle.Center), circle.Radius, circle.InnerRadius),
            PolygonHatchRegionRecord polygon => ReadPolygon(polygon),
            _ => throw new ArgumentException("The stored hatch region shape is unsupported.", nameof(region)),
        };
    }

    /// <summary>Copies a circular region to its portable representation.</summary>
    public static CircularHatchRegionRecord ToRecord(CircularHatchRegion circle)
    {
        ArgumentNullException.ThrowIfNull(circle);
        return new(new(circle.Center.X, circle.Center.Y), circle.Radius, circle.InnerRadius);
    }

    private static PolygonHatchRegion ReadPolygon(PolygonHatchRegionRecord polygon)
    {
        var holes = polygon.Holes.IsDefault ? [] : polygon.Holes;
        var pieces = polygon.Outer.IsDefault ? 0 : polygon.Outer.Length;
        if (holes.Length > HatchLimits.MaximumPieces / 3 || pieces > HatchLimits.MaximumPieces)
            throw new InvalidOperationException("The stored hatch region exceeds the boundary piece limit.");
        foreach (var loop in holes)
        {
            if (loop.IsDefault)
                continue;
            if (loop.Length > HatchLimits.MaximumPieces - pieces)
                throw new InvalidOperationException("The stored hatch region exceeds the boundary piece limit.");
            pieces += loop.Length;
        }
        var converted = ImmutableArray.CreateBuilder<ImmutableArray<Point2d>>(holes.Length);
        foreach (var loop in holes)
            converted.Add(ReadLoop(loop));
        return new(ReadLoop(polygon.Outer), converted.MoveToImmutable());
    }

    private static ImmutableArray<Point2d> ReadLoop(ImmutableArray<Coordinate2> coordinates)
    {
        if (coordinates.IsDefaultOrEmpty)
            return [];
        var points = ImmutableArray.CreateBuilder<Point2d>(coordinates.Length);
        foreach (var point in coordinates)
            points.Add(ToPoint(point));
        return points.MoveToImmutable();
    }

    private static HatchLineFamily ReadFamily(HatchFamilyRecord family) =>
        new(family.AngleRadians, ToPoint(family.Origin), family.TangentialStep, family.NormalStep, family.Dashes);

    private static Point2d ToPoint(Coordinate2 point) => new(point.X, point.Y);
    private static Coordinate2 WritePoint(Point2d point) => new(point.X, point.Y);
}
