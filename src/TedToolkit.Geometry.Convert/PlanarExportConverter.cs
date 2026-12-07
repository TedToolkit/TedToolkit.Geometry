using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Copies export geometry between kernel and portable coordinates.</summary>
public static class PlanarExportConverter
{
    /// <summary>Copies one prepared shape without changing its coordinates, intervals, or vertex order.</summary>
    public static PlanarPathShapeRecord ToRecord(PlanarPathShape shape) => shape switch
    {
        PlanarPathShape.Line line => new PlanarPathShapeRecord.Line(Write(line.Start), Write(line.End)),
        PlanarPathShape.Circle circle => new PlanarPathShapeRecord.Circle(Write(circle.Support.Center), circle.Support.Radius),
        PlanarPathShape.Arc arc => new PlanarPathShapeRecord.Arc(Write(arc.Support.Center), arc.Support.Radius, arc.StartDegrees, arc.EndDegrees),
        PlanarPathShape.Ellipse e => WriteEllipse(e.Geometry),
        PlanarPathShape.Spline spline => new PlanarPathShapeRecord.Spline(spline.Degree, spline.Knots,
            [.. spline.Controls.Select(Write)], spline.Weights),
        PlanarPathShape.Polyline polyline => new PlanarPathShapeRecord.Polyline(
            [.. polyline.Vertices.Select(v => new BulgedPathVertexRecord(Write(v.Point), v.Bulge))], polyline.Closed),
        _ => throw new ArgumentException("The export shape was not recognized.", nameof(shape)),
    };

    /// <summary>Reads an original source segment and retains its location for conversion errors.</summary>
    /// <exception cref="PlanarPathExportException">The portable source definition is invalid.</exception>
    public static PlanarProfileSegment ReadSourcePiece(ProfileSegmentRecord segment, int index, int count)
    {
        try
        {
            return PlanarProfileConverter.ToKernel(segment);
        }
        catch (ArgumentException e)
        {
            throw new PlanarPathExportException(e.Message, index, count);
        }
    }

    private static Coordinate2 Write(Point2d point) => new(point.X, point.Y);

    private static PlanarPathShapeRecord.Ellipse WriteEllipse(ProfileEllipseArc arc) =>
        new(Write(arc.Ellipse.Center), new(arc.Ellipse.MajorSemiAxis.X, arc.Ellipse.MajorSemiAxis.Y),
            arc.Ellipse.AxisRatio, arc.StartAngleRadians, arc.EndAngleRadians);
}
