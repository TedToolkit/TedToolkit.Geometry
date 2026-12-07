using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Prepares and bounds portable planar geometry for external writers.</summary>
public static class PlanarExportOperations
{
    /// <inheritdoc cref="PlanarPathExport.ValidatePath"/>
    public static void ValidatePath(ReadOnlySpan<ProfileSegmentRecord> segments, PlanarPathStyle style = PlanarPathStyle.Exact,
        double arcTolerance = 1e-7) => PlanarPathExport.ValidatePath(ReadPath(segments, style, arcTolerance), style, arcTolerance);

    /// <inheritdoc cref="PlanarPathExport.ValidatePiece"/>
    public static void ValidatePiece(ProfileSegmentRecord segment, int pieceIndex, int pieceCount) =>
        PlanarPathExport.ValidatePiece(PlanarExportConverter.ReadSourcePiece(segment, pieceIndex, pieceCount), pieceIndex, pieceCount);

    /// <inheritdoc cref="PlanarPathExport.ConvertPath"/>
    public static ImmutableArray<PlanarPathShapeRecord> ConvertPath(ReadOnlySpan<ProfileSegmentRecord> segments, bool closed,
        PlanarPathStyle style = PlanarPathStyle.Exact, PlanarPathEncoding? encoding = null, double arcTolerance = 1e-7) =>
        [.. PlanarPathExport.ConvertPath(ReadPath(segments, style, arcTolerance), closed, style, encoding, arcTolerance)
            .Select(PlanarExportConverter.ToRecord)];

    /// <inheritdoc cref="PlanarPathExport.RecognizeLoop"/>
    public static PlanarPathShapeRecord? RecognizeLoop(PlanarProfileLoopRecord loop, PlanarPathStyle style = PlanarPathStyle.Exact,
        PlanarPathEncoding? encoding = null, double arcTolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(loop);
        var geometry = new PlanarProfileLoop([.. ReadPath(loop.Segments.AsSpan(), style, arcTolerance)]);
        var shape = PlanarPathExport.RecognizeLoop(geometry, style, encoding, arcTolerance);
        return shape is null ? null : PlanarExportConverter.ToRecord(shape);
    }

    /// <inheritdoc cref="PlanarPathExport.ConvertPiece"/>
    public static PlanarPathShapeRecord ConvertPiece(ProfileSegmentRecord segment, int pieceIndex, int pieceCount,
        PlanarPathEncoding? encoding = null) =>
        PlanarExportConverter.ToRecord(PlanarPathExport.ConvertPiece(PlanarExportConverter.ReadSourcePiece(segment, pieceIndex, pieceCount),
            pieceIndex, pieceCount, encoding));

    /// <inheritdoc cref="PlanarGeometry.TryGetCircleExportBounds"/>
    public static bool TryGetCircleBounds(Coordinate2 center, double radius, out PlanarExportBoundsRecord bounds) =>
        WriteBounds(PlanarGeometry.TryGetCircleExportBounds(new(Read(center), radius), out var box), box, out bounds);

    /// <inheritdoc cref="PlanarGeometry.TryGetEllipseExportBounds"/>
    public static bool TryGetEllipseBounds(PlanarPathShapeRecord.Ellipse ellipse, out PlanarExportBoundsRecord bounds)
    {
        ArgumentNullException.ThrowIfNull(ellipse);
        var axis = new Vector2d(ellipse.MajorSemiAxis.X, ellipse.MajorSemiAxis.Y);
        var arc = new ProfileEllipseArc(new(Read(ellipse.Center), axis, ellipse.AxisRatio), ellipse.StartAngleRadians, ellipse.EndAngleRadians);
        return WriteBounds(PlanarGeometry.TryGetEllipseExportBounds(arc, out var box), box, out bounds);
    }

    /// <inheritdoc cref="PlanarGeometry.TryGetPointExportBounds"/>
    public static bool TryGetPointBounds(ReadOnlySpan<Coordinate2> points, out PlanarExportBoundsRecord bounds)
    {
        bounds = default;
        if (points.IsEmpty || points.Length > (64 << 20) / (2 * sizeof(double)))
            return false;
        var input = new Point2d[points.Length];
        for (var i = 0; i < input.Length; i++)
            input[i] = Read(points[i]);
        return WriteBounds(PlanarGeometry.TryGetPointExportBounds(input, out var box), box, out bounds);
    }

    /// <inheritdoc cref="PlanarGeometry.UnionExportBounds"/>
    public static PlanarExportBoundsRecord UnionBounds(PlanarExportBoundsRecord first, PlanarExportBoundsRecord second) =>
        Write(PlanarGeometry.UnionExportBounds(new(Read(first.Min), Read(first.Max)), new(Read(second.Min), Read(second.Max))));

    /// <inheritdoc cref="PlanarGeometry.TryTransformExportPoint"/>
    public static bool TryTransformPoint(Coordinate2 point, double scale, Coordinate2 translation, out Coordinate2 transformed)
    {
        var success = PlanarGeometry.TryTransformExportPoint(Read(point), scale, new(translation.X, translation.Y), out var mapped);
        transformed = Write(mapped);
        return success;
    }

    /// <summary>Applies a positive uniform scale and translation to a portable export shape.</summary>
    /// <param name="shape">The stored line, circle, arc, ellipse, spline, or bulged polyline.</param>
    /// <param name="scale">The finite positive uniform scale.</param>
    /// <param name="translation">The finite displacement after scaling.</param>
    /// <returns>The same shape kind with placed coordinates and lengths.</returns>
    /// <remarks>Ellipse axes and circular radii use ordinary scaling. Point coordinates use fused multiply-add.
    /// Arc endpoints keep their stored degrees, ellipse parameters keep their radians, and spline knots and weights retain their values.</remarks>
    /// <exception cref="ArgumentNullException">The shape is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale or translation is invalid.</exception>
    /// <exception cref="PlanarPathExportException">The source or placed geometry is invalid or the placement collapses distinct points.</exception>
    /// <exception cref="NotSupportedException">The shape kind has no portable placement.</exception>
    public static PlanarPathShapeRecord TransformShape(PlanarPathShapeRecord shape, double scale, Coordinate2 translation)
    {
        ArgumentNullException.ThrowIfNull(shape);
        if (shape is PlanarPathShapeRecord.Polyline polyline)
            return TransformBulgedPolyline(polyline, scale, translation);
        ValidatePlacement(scale, translation);

        return shape switch
        {
            PlanarPathShapeRecord.Line line => PlaceLine(line),
            PlanarPathShapeRecord.Circle circle => PlaceCircle(circle),
            PlanarPathShapeRecord.Arc arc => PlaceArc(arc),
            PlanarPathShapeRecord.Ellipse ellipse => PlaceEllipse(ellipse),
            PlanarPathShapeRecord.Spline spline => PlaceSpline(spline),
            _ => throw new NotSupportedException($"Placement does not support {shape.GetType().Name}."),
        };

        PlanarPathShapeRecord.Line PlaceLine(PlanarPathShapeRecord.Line line)
        {
            var start = PlacePoint(line.Start);
            var end = PlacePoint(line.End);
            if (line.Start != line.End && start == end)
                throw new PlanarPathExportException("The placement collapses a nonzero line.");
            return line with { Start = start, End = end };
        }

        PlanarPathShapeRecord.Circle PlaceCircle(PlanarPathShapeRecord.Circle circle)
        {
            var (center, radius) = PlaceCircularSupport(circle.Center, circle.Radius);
            return circle with { Center = center, Radius = radius };
        }

        PlanarPathShapeRecord.Arc PlaceArc(PlanarPathShapeRecord.Arc arc)
        {
            if (!double.IsFinite(arc.StartDegrees) || !double.IsFinite(arc.EndDegrees))
                throw new PlanarPathExportException("The arc angles must be finite.");
            var (center, radius) = PlaceCircularSupport(arc.Center, arc.Radius);
            return arc with { Center = center, Radius = radius };
        }

        (Coordinate2 Center, double Radius) PlaceCircularSupport(Coordinate2 center, double radius)
        {
            if (!(radius is > 0 and < double.PositiveInfinity))
                throw new PlanarPathExportException("The circular radius must be finite and positive.");
            var placed = PlacePoint(center);
            if (!TryScaleLength(radius, scale, out var length) || !TryGetCircleBounds(placed, length, out _))
                throw new PlanarPathExportException("The placed circular support has no finite positive enclosure.");
            return (placed, length);
        }

        PlanarPathShapeRecord.Ellipse PlaceEllipse(PlanarPathShapeRecord.Ellipse ellipse)
        {
            if (!TryGetEllipseBounds(ellipse, out _))
                throw new PlanarPathExportException("The source ellipse has invalid support or parameters.");
            var center = PlacePoint(ellipse.Center);
            if (!TryScaleAxis(ellipse.MajorSemiAxis, scale, out var axis))
                throw new PlanarPathExportException("The placed ellipse axis is nonfinite.");
            var placed = ellipse with { Center = center, MajorSemiAxis = axis };
            if (!TryGetEllipseBounds(placed, out _))
                throw new PlanarPathExportException("The placed ellipse has invalid support or parameters.");
            return placed;
        }

        PlanarPathShapeRecord.Spline PlaceSpline(PlanarPathShapeRecord.Spline spline)
        {
            ValidatePlacementSpline(spline);
            var source = spline.Controls;
            var controls = ImmutableArray.CreateBuilder<Coordinate2>(source.Length);
            for (var i = 0; i < source.Length; i++)
            {
                var placed = PlacePoint(source[i]);
                if (i > 0 && source[i - 1] != source[i] && controls[i - 1] == placed)
                    throw new PlanarPathExportException("The placement collapses adjacent distinct spline controls.");
                controls.Add(placed);
            }
            return spline with { Controls = controls.MoveToImmutable() };
        }

        Coordinate2 PlacePoint(Coordinate2 point) => TryTransformPoint(point, scale, translation, out var placed) ? placed :
            throw new PlanarPathExportException("The source or placed point is nonfinite.");
    }

    /// <summary>Scales and translates the stored vertices of a bulged polyline.</summary>
    /// <param name="polyline">The authored polyline with 2 to 200,000 vertices.</param>
    /// <param name="scale">The finite positive uniform scale.</param>
    /// <param name="translation">The finite displacement after scaling.</param>
    /// <returns>The placed vertices with their original outgoing bulges and closing flag.</returns>
    /// <remarks>Each coordinate uses one fused multiply-add. An intentional repeated vertex with a straight departing edge is allowed.
    /// An open polyline ends with a zero bulge. A closed polyline keeps its last vertex distinct from its first.</remarks>
    /// <exception cref="ArgumentNullException">The polyline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale or translation is invalid.</exception>
    /// <exception cref="PlanarPathExportException">The source or placed polyline is invalid, or the placement collapses distinct adjacent vertices.</exception>
    public static PlanarPathShapeRecord.Polyline TransformBulgedPolyline(PlanarPathShapeRecord.Polyline polyline, double scale,
        Coordinate2 translation)
    {
        ArgumentNullException.ThrowIfNull(polyline);
        ValidatePlacement(scale, translation);

        var source = polyline.Vertices.AsSpan();
        AdmitBulgedPolyline(source, polyline.Closed);
        var vertices = ImmutableArray.CreateBuilder<BulgedPathVertexRecord>(source.Length);
        for (var i = 0; i < source.Length; i++)
        {
            if (!TryTransformPoint(source[i].Point, scale, translation, out var placed))
                throw new PlanarPathExportException("The placed bulged polyline contains a nonfinite point.");
            if (i > 0 && source[i - 1].Point != source[i].Point && vertices[i - 1].Point == placed)
                throw new PlanarPathExportException("The placement collapses adjacent distinct bulged vertices.");
            vertices.Add(source[i] with { Point = placed });
        }
        var result = vertices.MoveToImmutable();
        AdmitBulgedPolyline(result.AsSpan(), polyline.Closed);
        return new(result, polyline.Closed);
    }

    private static void ValidatePlacement(double scale, Coordinate2 translation)
    {
        if (!IsFinite(translation))
            throw new ArgumentOutOfRangeException(nameof(translation));
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArgumentOutOfRangeException(nameof(scale));
    }

    private static void ValidatePlacementSpline(PlanarPathShapeRecord.Spline spline)
    {
        if (spline.Degree is < 1 or > byte.MaxValue)
            throw new PlanarPathExportException("The spline degree must be from 1 through 255.");
        try
        {
            new SplineCurve2dRecord(spline.Degree, spline.Controls, spline.Knots).ValidateStructure();
        }
        catch (ArgumentException error)
        {
            throw new PlanarPathExportException(error.Message);
        }

        var start = spline.Knots[spline.Degree];
        var end = spline.Knots[spline.Controls.Length];
        var previous = start;
        var repetitions = 0;
        for (var i = spline.Degree + 1; i < spline.Controls.Length; i++)
        {
            var knot = spline.Knots[i];
            if (!(knot > start && knot < end))
                throw new PlanarPathExportException("The spline endpoint knot multiplicity exceeds degree plus one.");
            repetitions = knot == previous ? repetitions + 1 : 1;
            if (repetitions > spline.Degree)
                throw new PlanarPathExportException("The spline has a discontinuous interior knot.");
            previous = knot;
        }

        var weights = spline.Weights.AsSpan();
        if (!weights.IsEmpty && weights.Length != spline.Controls.Length)
            throw new PlanarPathExportException("The spline weight count does not match its controls.");
        foreach (var weight in weights)
            if (!(weight is > 0 and < double.PositiveInfinity))
                throw new PlanarPathExportException("Spline weights must be finite and positive.");
    }

    /// <inheritdoc cref="PlanarGeometry.TryScaleExportLength"/>
    public static bool TryScaleLength(double value, double scale, out double length) =>
        PlanarGeometry.TryScaleExportLength(value, scale, out length);

    /// <inheritdoc cref="PlanarGeometry.TryScaleExportAxis"/>
    public static bool TryScaleAxis(Coordinate2 axis, double scale, out Coordinate2 transformed)
    {
        var success = PlanarGeometry.TryScaleExportAxis(new(axis.X, axis.Y), scale, out var value);
        transformed = new(value.X, value.Y);
        return success;
    }

    /// <inheritdoc cref="PlanarGeometry.AreExportArcFieldsFinite"/>
    public static bool AreArcFieldsFinite(double start, double end) => PlanarGeometry.AreExportArcFieldsFinite(start, end);

    /// <inheritdoc cref="PlanarGeometry.HasFiniteExportAxis"/>
    public static bool HasFiniteAxis(Coordinate2 axis) => PlanarGeometry.HasFiniteExportAxis(new(axis.X, axis.Y));

    /// <inheritdoc cref="PlanarGeometry.IsFiniteExportSpan"/>
    public static bool IsFiniteSpan(double start, double end) => PlanarGeometry.IsFiniteExportSpan(start, end);

    /// <inheritdoc cref="PlanarGeometry.AreFiniteExportDegrees"/>
    public static bool AreFiniteDegrees(double value) => PlanarGeometry.AreFiniteExportDegrees(value);

    /// <inheritdoc cref="PlanarGeometry.HaveDistinctExportDegrees"/>
    public static bool HaveDistinctDegrees(double start, double end) => PlanarGeometry.HaveDistinctExportDegrees(start, end);

    /// <inheritdoc cref="PlanarGeometry.ReadBulgedArc"/>
    public static ProfileArcRecord? ReadBulgedArc(BulgedPathVertexRecord from, Coordinate2 to) =>
        PlanarGeometry.ReadBulgedArc(new(Read(from.Point), from.Bulge), Read(to)) is { } arc
            ? new(Write(arc.Center), arc.Radius, arc.StartAngleRadians, arc.SweepRadians) : null;

    /// <inheritdoc cref="PlanarGeometry.GetBulgedEdgePoints"/>
    public static Coordinate2[] GetBulgedEdgePoints(BulgedPathVertexRecord from, Coordinate2 to) =>
        Array.ConvertAll(PlanarGeometry.GetBulgedEdgePoints(new(Read(from.Point), from.Bulge), Read(to)), Write);

    /// <inheritdoc cref="PlanarGeometry.TryGetBulgedExportBounds"/>
    public static bool TryGetBulgedBounds(ReadOnlySpan<BulgedPathVertexRecord> vertices, bool closed, out PlanarExportBoundsRecord bounds,
        int maximumVertices = PlanarPathExport.MaximumPathItems, int maximumWork = PlanarGeometry.MaximumBulgedBoundsWork)
    {
        bounds = default;
        if (!PlanarGeometry.AllowsBulgedBoundsWork(vertices.Length, closed, maximumVertices, maximumWork))
            return false;
        var input = new BulgedPathVertex[vertices.Length];
        for (var i = 0; i < input.Length; i++)
            input[i] = new(Read(vertices[i].Point), vertices[i].Bulge);
        return WriteBounds(PlanarGeometry.TryGetBulgedExportBounds(input, closed, out var box, maximumVertices, maximumWork), box, out bounds);
    }

    // Numeric geometry admission for the SolidCraft DXF copy path. Conservative interval bounds have a stricter domain.
    private static void AdmitBulgedPolyline(ReadOnlySpan<BulgedPathVertexRecord> vertices, bool closed)
    {
        if (vertices.Length is < 2 or > PlanarPathExport.MaximumPathItems)
            throw new PlanarPathExportException("A bulged polyline requires 2 to 200,000 vertices.");
        foreach (var vertex in vertices)
            if (!IsFinite(vertex.Point) || !(Math.Abs(vertex.Bulge) <= 1))
                throw new PlanarPathExportException("A bulged polyline contains a nonfinite value or an arc beyond a half turn.");
        if (!closed && vertices[^1].Bulge != 0)
            throw new PlanarPathExportException("An open bulged polyline must end with a zero bulge.");
        if (closed && vertices[0].Point == vertices[^1].Point)
            throw new PlanarPathExportException("A closed bulged polyline must omit a duplicate seam vertex.");

        var edgeCount = closed ? vertices.Length : vertices.Length - 1;
        for (var i = 0; i < edgeCount; i++)
        {
            var from = vertices[i];
            var to = vertices[(i + 1) % vertices.Length].Point;
            if (from.Bulge != 0 && PlanarGeometry.ReadBulgedArc(new(Read(from.Point), from.Bulge), Read(to)) is null)
                throw new PlanarPathExportException("A bulged polyline arc has collapsed or nonfinite geometry.");
        }
    }

    private static PlanarProfileSegment[] ReadPath(ReadOnlySpan<ProfileSegmentRecord> segments, PlanarPathStyle style, double tolerance)
    {
        PlanarPathExport.ValidatePath([], style, tolerance);
        if (segments.Length > PlanarPathExport.MaximumPathItems)
            throw new PlanarPathExportException("The input piece budget is exceeded.");
        var result = new PlanarProfileSegment[segments.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = PlanarExportConverter.ReadSourcePiece(segments[i], i, result.Length);
        return result;
    }

    private static Point2d Read(Coordinate2 point) => new(point.X, point.Y);
    private static bool IsFinite(Coordinate2 point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
    private static Coordinate2 Write(Point2d point) => new(point.X, point.Y);
    private static PlanarExportBoundsRecord Write(Bounds2d bounds) => new(Write(bounds.Min), Write(bounds.Max));

    private static bool WriteBounds(bool success, Bounds2d box, out PlanarExportBoundsRecord bounds)
    {
        bounds = success ? Write(box) : default;
        return success;
    }
}
