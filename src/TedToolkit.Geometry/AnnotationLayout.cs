// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cad-geom/src/annotation.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Locates text between the two inset ends of a frame axis.</summary>
public enum AnnotationAlignment
{
    /// <summary>The start of the text or its first line.</summary>
    Start,
    /// <summary>Halfway between the two margins.</summary>
    Middle,
    /// <summary>The end of the text or its last line.</summary>
    End,
}

/// <summary>Insets on the four local sides of a text box, in drawing units.</summary>
public readonly record struct AnnotationMargins(double Left, double Top, double Right, double Bottom);

/// <summary>A text box on a drawing plane with positive Y pointing down.</summary>
public sealed class AnnotationTextFrame
{
    private readonly Vector2d _along;
    private readonly Vector2d _down;

    private AnnotationTextFrame(Vector2d along, Vector2d down, Bounds2d extent) =>
        (_along, _down, Extent) = (along, down, extent);

    /// <summary>The bounds along the text (U) and down its lines (V), measured from the drawing origin.</summary>
    public Bounds2d Extent { get; }

    private static Bounds2d EmptyExtent => new(double.MaxValue, double.MaxValue, double.MinValue, double.MinValue);

    /// <summary>Creates an empty frame rotated counterclockwise as seen on the drawing, in degrees.</summary>
    public static AnnotationTextFrame Turned(double angleDegrees)
    {
        var (sin, cos) = Math.SinCos(angleDegrees * (Math.PI / 180));
        return new(new(cos, -sin), new(sin, cos), EmptyExtent);
    }

    /// <summary>Returns a frame expanded to include a drawing point.</summary>
    public AnnotationTextFrame Include(Point2d point)
    {
        var offset = point.OffsetFrom(default);
        var s = offset.Dot(_along);
        var t = offset.Dot(_down);
        return new(_along, _down, new(double.MinNumber(Extent.Min.X, s), double.MinNumber(Extent.Min.Y, t),
            double.MaxNumber(Extent.Max.X, s), double.MaxNumber(Extent.Max.Y, t)));
    }

    /// <summary>Maps coordinates along the text and down its lines to the drawing plane.</summary>
    public Point2d At(double along, double down) =>
        new(_along.X * along + _down.X * down, _along.Y * along + _down.Y * down);

    /// <summary>Gets the four corners in outline order, starting at the local top left.</summary>
    public Point2d[] Corners()
    {
        var min = Extent.Min;
        var max = Extent.Max;
        return [At(min.X, min.Y), At(max.X, min.Y), At(max.X, max.Y), At(min.X, max.Y)];
    }

    /// <summary>Bounds this box on the axes of another frame, using only that frame's orientation.</summary>
    public AnnotationTextFrame OnAxesOf(AnnotationTextFrame axes)
    {
        ArgumentNullException.ThrowIfNull(axes);
        var frame = new AnnotationTextFrame(axes._along, axes._down, EmptyExtent);
        foreach (var corner in Corners())
            frame = frame.Include(corner);
        return frame;
    }

    /// <summary>Returns the text anchor and wrap width after applying finite positive margins.</summary>
    /// <remarks>Mirroring exchanges the horizontal anchor ends. Excessive margins collapse an axis to its original midpoint.</remarks>
    public (Point2d Position, double Width) Anchor(AnnotationMargins margins, AnnotationAlignment along,
        AnnotationAlignment down, bool mirror = false)
    {
        var (left, right) = Inset(Extent.Min.X, Extent.Max.X, margins.Left, margins.Right);
        var (top, bottom) = Inset(Extent.Min.Y, Extent.Max.Y, margins.Top, margins.Bottom);
        var s = mirror ? Pick(along, right, left) : Pick(along, left, right);
        return (At(s, Pick(down, top, bottom)), right - left);

        static (double, double) Inset(double low, double high, double first, double last)
        {
            var start = low + (double.IsFinite(first) && first > 0 ? first : 0);
            var end = high - (double.IsFinite(last) && last > 0 ? last : 0);
            var middle = (low + high) * .5;
            return start <= end ? (start, end) : (middle, middle);
        }

        static double Pick(AnnotationAlignment alignment, double start, double end) => alignment switch
        {
            AnnotationAlignment.Start => start,
            AnnotationAlignment.Middle => (start + end) * .5,
            AnnotationAlignment.End => end,
            _ => throw new ArgumentOutOfRangeException(nameof(alignment)),
        };
    }
}

/// <summary>Widths of the optional outline, header, row and column strokes of a table.</summary>
public readonly record struct AnnotationTableWidths(double? Outline = null, double? Header = null,
    double? Rows = null, double? Columns = null);

/// <summary>A table stroke through its ordered points, optionally closed back to the first.</summary>
public readonly record struct AnnotationLine(ImmutableArray<Point2d> Points, bool Closed, double Width);

/// <summary>The geometry measured by a drawing dimension.</summary>
public enum AnnotationDimensionKind
{
    /// <summary>Measures parallel to the line between the two features.</summary>
    Aligned,
    /// <summary>Measures the horizontal separation.</summary>
    Horizontal,
    /// <summary>Measures the vertical separation.</summary>
    Vertical,
    /// <summary>Marks the first point with an arrow.</summary>
    Leader,
    /// <summary>Marks the second point and extends out from the first along their radius.</summary>
    Radial,
    /// <summary>Draws a cross centered on the first point, through the second.</summary>
    Center,
}

/// <summary>Barb length, extension gap, extension overrun and arrow direction for a dimension.</summary>
public readonly record struct AnnotationDimensionStyle(double ArrowLength = 0, double ExtensionOffset = 0,
    double ExtensionHeight = 0, bool Inward = false);

/// <summary>Constructs table and dimension geometry in drawing units on a Y-down plane.</summary>
public static class AnnotationLayout
{
    /// <summary>Emits the optional outline followed by each cell's right and bottom separators in input order.</summary>
    /// <param name="table">The frame around the table.</param>
    /// <param name="cells">Cell bounds in the table's local axes, one rectangle for each merged cell.</param>
    /// <param name="widths">A missing header width inherits the row width. Other missing widths omit those lines.</param>
    /// <returns>Strokes in drawing coordinates. Edges within 1e-6 drawing units share a table boundary.</returns>
    public static ImmutableArray<AnnotationLine> TableLines(AnnotationTextFrame table,
        ReadOnlySpan<Bounds2d> cells, AnnotationTableWidths widths)
    {
        ArgumentNullException.ThrowIfNull(table);
        const double near = 1e-6;
        var top = table.Extent.Min.Y;
        var edge = table.Extent.Max;
        var firstRow = double.PositiveInfinity;
        foreach (var cell in cells)
            if (Math.Abs(cell.Min.Y - top) <= near)
                firstRow = double.MinNumber(firstRow, cell.Max.Y);

        var lines = ImmutableArray.CreateBuilder<AnnotationLine>();
        if (widths.Outline is { } outline)
            lines.Add(new([.. table.Corners()], true, outline));
        foreach (var cell in cells)
        {
            var min = cell.Min;
            var max = cell.Max;
            if (widths.Columns is { } column && max.X < edge.X - near)
                lines.Add(new([table.At(max.X, min.Y), table.At(max.X, max.Y)], false, column));

            var header = Math.Abs(min.Y - top) <= near && Math.Abs(max.Y - firstRow) <= near;
            var under = header ? widths.Header ?? widths.Rows : widths.Rows;
            if (under is { } row && max.Y < edge.Y - near)
                lines.Add(new([table.At(min.X, max.Y), table.At(max.X, max.Y)], false, row));
        }
        return lines.ToImmutable();
    }

    /// <summary>Constructs the ordered segments of a dimension, omitting nonfinite and zero-length strokes.</summary>
    /// <param name="kind">How to measure or mark the features.</param>
    /// <param name="first">The first feature in drawing coordinates.</param>
    /// <param name="second">The second feature in drawing coordinates.</param>
    /// <param name="distance">The signed dimension height, or the outward leader length for a radial dimension.</param>
    /// <param name="style">Arrow and extension sizes in drawing units.</param>
    /// <param name="text">Chooses the closer of the two possible dimension lines when supplied.</param>
    /// <returns>Null when the required direction of an aligned or radial measurement is undefined.</returns>
    public static ImmutableArray<PlanarSegment2d>? DimensionLines(AnnotationDimensionKind kind, Point2d first,
        Point2d second, double distance = 0, AnnotationDimensionStyle style = default, Point2d? text = null)
    {
        var lines = ImmutableArray.CreateBuilder<PlanarSegment2d>();
        var arm = second.OffsetFrom(first);
        switch (kind)
        {
            case AnnotationDimensionKind.Aligned:
            case AnnotationDimensionKind.Horizontal:
            case AnnotationDimensionKind.Vertical:
                Vector2d along;
                if (kind == AnnotationDimensionKind.Horizontal)
                    along = new(arm.X < 0 ? -1 : 1, 0);
                else if (kind == AnnotationDimensionKind.Vertical)
                    along = new(0, arm.Y < 0 ? -1 : 1);
                else if (!TryDirection(arm, out along))
                    return null;

                var (a, b) = Crossings(along, distance);
                if (text is { } anchor)
                {
                    var other = Crossings(along, -distance);
                    if (MidpointDistanceSquared(other.A, other.B, anchor) < MidpointDistanceSquared(a, b, anchor))
                        (a, b) = other;
                }

                Extend(first, a);
                Extend(second, b);
                Add(a, b);
                if (TryDirection(b.OffsetFrom(a), out var direction))
                {
                    var back = direction * (style.Inward ? -1 : 1);
                    Arrow(a, back);
                    Arrow(b, back * -1);
                }
                break;
            case AnnotationDimensionKind.Leader:
                Add(first, second);
                if (TryDirection(arm, out var leader))
                    Arrow(first, leader);
                break;
            case AnnotationDimensionKind.Radial:
                if (!TryDirection(arm, out var radial))
                    return null;
                Add(second, second.Along(radial, Positive(distance)));
                Arrow(second, radial);
                break;
            case AnnotationDimensionKind.Center:
                var across = new Vector2d(-arm.Y, arm.X);
                Add(first.Along(arm, -1), first.Along(arm, 1));
                Add(first.Along(across, -1), first.Along(across, 1));
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(kind));
        }
        return lines.ToImmutable();

        (Point2d A, Point2d B) Crossings(Vector2d along, double height)
        {
            var shift = new Vector2d(-along.Y, along.X) * height;
            return kind switch
            {
                AnnotationDimensionKind.Horizontal => (new(first.X, first.Y + shift.Y), new(second.X, first.Y + shift.Y)),
                AnnotationDimensionKind.Vertical => (new(first.X + shift.X, first.Y), new(first.X + shift.X, second.Y)),
                _ => (first.Along(shift, 1), second.Along(shift, 1)),
            };
        }

        void Extend(Point2d feature, Point2d crossing)
        {
            var delta = crossing.OffsetFrom(feature);
            if (!TryDirection(delta, out var unit))
                return;
            var offset = Positive(style.ExtensionOffset);
            var start = delta.LengthSquared > offset * offset ? feature.Along(unit, offset) : crossing;
            Add(start, crossing.Along(unit, Positive(style.ExtensionHeight)));
        }

        void Arrow(Point2d tip, Vector2d back)
        {
            if (!(style.ArrowLength > 0))
                return;
            const double angle = 30 * (Math.PI / 180);
            Add(tip.Along(back.Rotate(angle), style.ArrowLength), tip);
            Add(tip.Along(back.Rotate(-angle), style.ArrowLength), tip);
        }

        void Add(Point2d start, Point2d end)
        {
            if (start.IsFinite && end.IsFinite && start.DistanceSquaredTo(end) > 1e-18)
                lines.Add(new(start, end));
        }

        static double MidpointDistanceSquared(Point2d a, Point2d b, Point2d anchor) =>
            new Point2d((a.X + b.X) * .5, (a.Y + b.Y) * .5).DistanceSquaredTo(anchor);

        static bool TryDirection(Vector2d vector, out Vector2d unit)
        {
            var length = vector.Length;
            unit = length > 1e-9 ? vector * (1 / length) : default;
            return length > 1e-9;
        }

        static double Positive(double value) => value > 0 ? value : 0;
    }
}
