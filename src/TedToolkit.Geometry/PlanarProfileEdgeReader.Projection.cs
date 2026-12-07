using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A planar curve or point read from a spatial curve or projected outline.</summary>
public abstract record PlanarCurvePiece
{
    /// <summary>A line, circular arc, or free-form segment.</summary>
    public sealed record Segment(PlanarProfileSegment Geometry) : PlanarCurvePiece;

    /// <summary>An isolated point, such as a projected edge seen end-on.</summary>
    public sealed record Point(Point2d Position) : PlanarCurvePiece;

    /// <summary>A planar circle given by its center and radius.</summary>
    public sealed record Circle(Point2d Center, double Radius) : PlanarCurvePiece;

    /// <summary>A counterclockwise outline arc with its authored endpoints.</summary>
    /// <remarks>The end locations can include small displacements from endpoint snapping.</remarks>
    public sealed record Arc(Point2d Center, Point2d Start, Point2d End) : PlanarCurvePiece;

    /// <summary>A full ellipse defined by its center, one major-axis endpoint and the minor radius.</summary>
    public sealed record Ellipse(Point2d Center, Point2d MajorEnd, double MinorRadius) : PlanarCurvePiece;

    /// <summary>A planar spline specified by control points or interpolation points.</summary>
    /// <remarks>An empty weight array denotes a polynomial. Knots may be omitted for an implicit uniform definition.</remarks>
    public sealed record Spline(int Degree, ImmutableArray<double> Knots, ImmutableArray<Point2d> Controls,
        ImmutableArray<double> Weights) : PlanarCurvePiece
    {
        /// <summary>Gets whether the points are interpolated instead of used as controls.</summary>
        public bool UsesFitPoints { get; init; }

        /// <summary>Gets whether the spline closes periodically.</summary>
        public bool IsPeriodic { get; init; }
    }
}

internal sealed partial class PlanarProfileEdgeReader
{
    internal const int ProjectionWorkLimit = 262_144;

    internal static PlanarCurvePiece? Project(BrepEdge edge, Frame3d frame, double zone, bool reversed, bool parallelOnly,
        (Point3d Start, Point3d End) endpoints, double tolerance)
    {
        var analyticBudget = ProjectionWorkLimit / 2;
        var reader = new PlanarProfileEdgeReader(frame, zone, analyticBudget);
        try
        {
            if (reader.ReadPieces(edge, reversed, endpoints.Start, endpoints.End, tolerance, splitFreeFormSpans: false,
                    combineFullTurn: true) is [var segment] &&
                (edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve) || segment is ProfileLine or ProfileArc))
                return new PlanarCurvePiece.Segment(segment);
        }
        catch (Exception e) when (e is ArgumentException or ArithmeticException or NotSupportedException)
        {
            // The remaining work is available for the spline representation.
        }
        var fallback = new PlanarProfileEdgeReader(frame, zone, ProjectionWorkLimit - analyticBudget + reader._work);
        try
        {
            return fallback.ProjectSpline(edge, reversed, parallelOnly, endpoints, tolerance);
        }
        catch (Exception e) when (e is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private PlanarCurvePiece.Spline? ProjectSpline(BrepEdge edge, bool reversed, bool parallelOnly,
        (Point3d Start, Point3d End) endpoints, double tolerance)
    {
        var curve = edge.Curve;
        var interval = edge.Interval;
        if (curve is null || !(interval.Length > 0 && double.IsFinite(interval.Length) &&
            interval.Min >= curve.DomainStart && interval.Max <= curve.DomainEnd))
            return null;
        BSplineCurve spline;
        if (curve is Line3d or LineSegment3d)
        {
            if (!Charge(1))
                return null;
            var line = new LineSegment3d(curve.Evaluate(interval.Min), curve.Evaluate(interval.Max));
            spline = line.ToBSplineCurve(interval);
        }
        else
        {
            if (ExactCurveSplineForm.Read(curve, interval) is not { } form)
                return null;
            var source = form.Spline;
            if (source.Degree is < 1 or > 32 || source.ControlPoints.Length > 4096 || source.Knots.Length > 8192 ||
                !Charge(2L * source.ControlPoints.Length * (source.Degree + 1)))
                return null;
            spline = source.Extract(form.Domain);
        }

        var controls = spline.ControlPoints;
        var weights = spline.Weights;
        var knots = spline.Knots.ToArray();
        var first = reversed ? controls[^1] : controls[0];
        var last = reversed ? controls[0] : controls[^1];
        if (!(first.OffsetFrom(endpoints.Start).Length <= tolerance && last.OffsetFrom(endpoints.End).Length <= tolerance))
            return null;
        if (reversed)
        {
            Array.Reverse(knots);
            for (var i = 0; i < knots.Length; i++)
                knots[i] = -knots[i];
        }
        var scale = weights.IsEmpty ? 1d : 0d;
        foreach (var weight in weights)
            scale = Math.Max(weight, scale);
        var xy = new Point2d[controls.Length];
        var normalized = new double[controls.Length];
        var rational = false;
        var level = frame.ToLocal(first).Z;
        var originLength = frame.Origin.OffsetFrom(default).Length;
        for (var i = 0; i < controls.Length; i++)
        {
            var j = reversed ? controls.Length - 1 - i : i;
            var point = controls[j];
            var weight = weights.IsEmpty ? 1 : weights[j] / scale;
            var local = frame.ToLocal(point);
            var uncertainty = (Math.Abs(point.X) + Math.Abs(point.Y) + Math.Abs(point.Z) + originLength) * (Roundoff * 256);
            if (!(weight >= 1e-12 && uncertainty <= tolerance * .1 && double.IsFinite(local.X) && double.IsFinite(local.Y)) ||
                parallelOnly && !(Math.Abs(local.Z - level) + uncertainty <= tolerance))
                return null;
            xy[i] = new(local.X, local.Y);
            normalized[i] = weight;
            rational |= weight != 1;
        }
        return new(spline.Degree, [.. knots], [.. xy], rational ? [.. normalized] : []);
    }
}

public static partial class PlanarSplineOperations
{
    /// <summary>Reads a curve interval as an analytic or exact spline piece in a planar frame.</summary>
    /// <param name="source">The spatial source curve.</param>
    /// <param name="interval">The finite modeled interval to read.</param>
    /// <param name="target">The target planar frame.</param>
    /// <param name="options">Direction, parallel eligibility, and an optional reading tolerance.</param>
    /// <param name="expectedEndpoints">Optional world endpoints in traversal order.</param>
    /// <returns>The planar piece or null if it cannot be read. A reversed spline uses negated, reversed source knots.</returns>
    /// <exception cref="ArgumentException">The frame or endpoints are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    public static PlanarCurvePiece? ReadPlanarPiece(this ICurve3d source, ParameterInterval interval, Frame3d target,
        BoundedCurveProjectionOptions options = default, (Point3d Start, Point3d End)? expectedEndpoints = null)
    {
        ArgumentNullException.ThrowIfNull(source);
        ValidateFrame(target, nameof(target));
        if (!(interval.Min >= source.DomainStart && interval.Max <= source.DomainEnd &&
              interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var tolerance = options.Tolerance ?? Brep.DefaultTolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        if (expectedEndpoints is { } ends && (!ends.Start.IsFinite || !ends.End.IsFinite))
            throw new ArgumentException("The expected endpoints must be finite.", nameof(expectedEndpoints));
        try
        {
            var endpoints = expectedEndpoints ?? (source.Evaluate(options.Reversed ? interval.Max : interval.Min),
                source.Evaluate(options.Reversed ? interval.Min : interval.Max));
            return PlanarProfileEdgeReader.Project(new(source, interval, null, null), target, Brep.DefaultTolerance,
                options.Reversed, options.RequireParallel, endpoints, tolerance);
        }
        catch (Exception e) when (e is ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
