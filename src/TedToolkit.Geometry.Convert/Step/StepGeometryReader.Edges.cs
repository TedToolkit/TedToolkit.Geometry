// Adapts edge geometry, parameter bounds and oriented uses in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

using System.Collections.Concurrent;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaxEdgeDepth = 4;
    private const double MaximumVertexReach = 1;
    private const double VertexGapMargin = 1.5;
    private readonly ConcurrentDictionary<ulong, StepEdgeCurve> _edges = new();

    /// <summary>Reads a STEP edge on a line, polyline, conic, or B-spline, including a proper curve replica.</summary>
    /// <param name="id">The EDGE_CURVE instance ID.</param>
    /// <returns>The shared edge, bounded and oriented in increasing curve-parameter order.</returns>
    /// <remarks>
    /// Small reversals of a spline control polygon can be repaired within the file's distance uncertainty.
    /// A projected line span whose support misses an endpoint beyond the allowed reach uses the segment between the authored vertices.
    /// Open conics use exact quadratic splines. Circular splines retain their STEP parameters in the returned edge.
    /// Hyperbola knots use the STEP parameter values at the ends of the pieces.
    /// Values between those knots use the spline's rational parameterization.
    /// </remarks>
    /// <exception cref="StepGeometryException">An entity, vertex, or edge interval is invalid.</exception>
    /// <exception cref="NotSupportedException">The support has no compatible edge representation.</exception>
    /// <exception cref="ArithmeticException">The replica exceeds the finite range.</exception>
    public StepEdgeCurve ReadEdge(ulong id) => _edges.GetOrAdd(id, ReadEdgeEntity);

    /// <summary>Reads an edge occurrence, following nested orientation flags to the shared edge.</summary>
    /// <param name="id">An ORIENTED_EDGE, SEAM_EDGE, or EDGE_CURVE instance ID.</param>
    /// <returns>The shared edge and its direction for this occurrence.</returns>
    /// <exception cref="StepGeometryException">The edge or its orientation references are invalid.</exception>
    /// <exception cref="NotSupportedException">The support has no compatible edge representation.</exception>
    /// <exception cref="ArithmeticException">The replica exceeds the finite range.</exception>
    public StepEdgeUse ReadEdgeUse(ulong id)
    {
        var occurrence = ReadData(() => _geometryRecords.ReadTopologyEdgeUse(id, MaxEdgeDepth));
        var edge = ReadEdge(occurrence.EdgeId);
        return new(edge, edge.IsReversed ^ !occurrence.IsForward);
    }

    private StepEdgeCurve ReadEdgeEntity(ulong id)
    {
        var record = ReadData(() => _geometryRecords.ReadTopologyEdge(id));
        var start = ReadEdgeVertex(record.StartVertexId);
        var end = ReadEdgeVertex(record.EndVertexId);
        var hasAuthoredParameterCurve = false;
        var support = ReadEdgeSupport(record.CurveId, 0, ref hasAuthoredParameterCurve);
        var sameSense = record.SameSense;
        var uncertainty = DistanceToleranceMillimeters;
        var tolerance = Math.Max(uncertainty,
            Math.Max(start.Point.MaximumMagnitude, end.Point.MaximumMagnitude) * 4e-15);
        var edge = support switch
        {
            BSplineCurve spline => BoundSplineEdgeWithCircularForm(id, SplineControlRepair.Unfold(spline, uncertainty),
                start, end, sameSense, tolerance, hasAuthoredParameterCurve),
            Polyline3d polyline => BoundPolylineEdge(id, polyline, start, end, sameSense, tolerance),
            Line3d line => BoundLine(id, line, start, end, sameSense),
            Circle3d circle => BoundConic(id, circle, circle.Frame, circle.Radius, circle.Radius, start, end, sameSense),
            Ellipse3d ellipse => BoundConic(id, ellipse, ellipse.Frame, ellipse.XRadius, ellipse.YRadius, start, end, sameSense),
            Parabola3d parabola => BoundOpenConic(id, start, end, sameSense, parabola.GetParameterCandidate, parabola.ToBSplineCurve),
            Hyperbola3d hyperbola => BoundOpenConic(id, start, end, sameSense, hyperbola.GetParameterCandidate,
                interval => HyperbolaSpline(hyperbola, interval)),
            _ => throw new NotSupportedException($"STEP edge #{id} has an unsupported geometric support."),
        };
        ReadEndpointReaches(edge);
        return edge;
    }

    private static StepEdgeCurve BoundConic(ulong id, ICurve3d curve, Frame3d frame, double radiusX, double radiusY,
        StepVertex start, StepVertex end, bool sameSense)
    {
        var t0 = StepEdgeParameters.GetConicAngle(frame, radiusX, radiusY, start.Point);
        var t1 = StepEdgeParameters.GetConicAngle(frame, radiusX, radiusY, end.Point);
        var first = sameSense ? t0 : t1;
        var last = sameSense ? t1 : t0;
        var sweep = start.Point == end.Point ? Math.Tau : PeriodicParameterMath.PositiveRemainder(last - first, Math.Tau);
        if (!(sweep > 0) || !(first + sweep > first))
            throw new StepGeometryException(id, "The conic edge has an empty interval.");
        return new(id, curve, new(first, first + sweep), sameSense ? start : end, sameSense ? end : start, !sameSense, false);
    }

    private static StepEdgeCurve BoundLine(ulong id, Line3d line, StepVertex start, StepVertex end, bool sameSense)
    {
        // topology.rs::Builder::edge treats a LINE whose endpoint vertices coincide as closed.
        if (start.Point == end.Point)
            throw new StepGeometryException(id, "A closed edge on a line.");
        if (!line.Direction.TryNormalizeDirection(out var direction))
            throw new StepGeometryException(id, "The line edge has an empty interval.");
        var speed = line.Direction.Length;
        var t0 = start.Point.OffsetFrom(line.Origin).Dot(direction) / speed;
        var t1 = end.Point.OffsetFrom(line.Origin).Dot(direction) / speed;
        if (!(double.IsFinite(t0) && double.IsFinite(t1)))
            throw new StepGeometryException(id, "The projected line interval is nonfinite.");
        var reversed = t0 > t1;
        var interval = new ParameterInterval(t0, t1);
        var span = interval.Length;
        var offset = Math.Max(Math.Abs(t0), Math.Abs(t1)) * speed;
        if (!(span * speed > 1e-12 * (1 + offset)))
            throw new StepGeometryException(id, "The line edge has an empty interval.");

        var (from, to) = reversed ? (end, start) : (start, end);
        var first = line.Evaluate(interval.Min);
        var last = line.Evaluate(interval.Max);
        var next = first.Along(line.Direction, 1);
        if (VertexGapMargin * Math.Max(first.OffsetFrom(from.Point).Length, last.OffsetFrom(to.Point).Length) > MaximumVertexReach)
        {
            // The projected parameters still determine the intrinsic direction of the edge.
            (first, last, next, span) = (from.Point, to.Point, to.Point, 1);
        }
        if (!LineSegment3d.TryCreate(first, last, out var segment))
            throw new StepGeometryException(id, "The line edge has an empty interval.");
        return new(id, segment, new(0, 1), from, to, reversed, sameSense == reversed)
        {
            LineForm = (first, next, span),
        };
    }

    private readonly record struct StepEndpointReach(double Distance, bool IsLineRoundoff);

    private static (StepEndpointReach Start, StepEndpointReach End) ReadEndpointReaches(StepEdgeCurve edge) =>
        (Reach(edge.Start, edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right), edge.Id, edge.LineForm.HasValue),
            Reach(edge.End, edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), edge.Id, edge.LineForm.HasValue));

    private static StepEndpointReach Reach(StepVertex vertex, Point3d mapped, ulong id, bool keepLineRoundoff)
    {
        var gap = VertexGapMargin * mapped.OffsetFrom(vertex.Point).Length;
        if (!(gap <= MaximumVertexReach))
            throw new StepGeometryException(id, $"Vertex #{vertex.Id} is off its edge support beyond the allowed reach.");
        var rounding = 4e-15 * Math.Max(vertex.Point.MaximumMagnitude, mapped.MaximumMagnitude);
        if (gap > rounding)
            return new(gap, IsLineRoundoff: false);
        // A projected LINE keeps its file support. Cover its measured endpoint residual as in SolidCore vertex_cover.
        return keepLineRoundoff && gap > 0 ? new(gap, IsLineRoundoff: true) : default;
    }

    private StepVertex ReadEdgeVertex(ulong id)
    {
        var vertex = ReadData(() => _geometryRecords.ReadTopologyVertex(id));
        return new(id, ReadPoint(vertex.PointId, 3));
    }

    private ICurve3d ReadEdgeSupport(ulong id, int depth, ref bool hasAuthoredParameterCurve)
    {
        if (depth > MaxEdgeDepth)
            throw new StepGeometryException(id, "The edge geometry is nested too deeply.");
        var entity = RequireEntity(id);
        if (entity.FindRecord("B_SPLINE_CURVE") is not null ||
            entity.Name is "B_SPLINE_CURVE_WITH_KNOTS" or "BEZIER_CURVE" or "UNIFORM_CURVE" or "QUASI_UNIFORM_CURVE")
            return ReadSplineCurve(entity, chartScale: null);
        if (entity.Records.Length != 1)
            throw new NotSupportedException($"STEP instance #{id} has no supported edge representation.");
        switch (entity.Name)
        {
            case "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE":
                if (entity.Parameters.ElementAtOrDefault(2) is StepParameter.List associated)
                    hasAuthoredParameterCurve |= associated.Items.Any(item => item is StepParameter.Reference reference &&
                        _exchange.Entities.TryGetValue(reference.Id, out var geometry) && geometry.Name == "PCURVE");
                goto case "TRIMMED_CURVE";
            case "TRIMMED_CURVE":
                return ReadEdgeSupport(ReferenceAt(entity, 1, "edge basis curve"), depth + 1, ref hasAuthoredParameterCurve);
            case "CURVE_REPLICA":
                var parent = ReadEdgeSupport(ReferenceAt(entity, 1, "replica parent curve"), depth + 1, ref hasAuthoredParameterCurve);
                var (transform, scale, isMirrored) = ReadSimilarity(ReferenceAt(entity, 2, "replica transformation"));
                if (isMirrored)
                    throw new NotSupportedException($"STEP instance #{id} is a reflected replica used as an edge.");
                return MoveEdgeSupport(id, parent, transform, scale);
            case "LINE" or "CIRCLE" or "ELLIPSE" or "PARABOLA" or "HYPERBOLA":
                return ReadAnalyticCurve(id);
            case "POLYLINE":
                return ReadPolyline(entity, chartScale: null);
            default:
                throw new NotSupportedException($"STEP instance #{id} has unsupported edge geometry '{entity.Name}'.");
        }
    }

    private static ICurve3d MoveEdgeSupport(ulong id, ICurve3d parent, Transform3d transform, double scale)
    {
        try
        {
            if (parent is Parabola3d parabola)
                return new Parabola3d(MoveOpenConicFrame(id, parabola.Frame, transform), parabola.FocalDistance * scale);
            if (parent is Hyperbola3d hyperbola)
                return new Hyperbola3d(MoveOpenConicFrame(id, hyperbola.Frame, transform),
                    hyperbola.SemiAxis * scale, hyperbola.SemiImaginaryAxis * scale);
            var moved = Brep.MapCurve(parent, transform);
            return moved is Line3d or Circle3d or Ellipse3d or BSplineCurve or Polyline3d ? moved :
                throw new StepGeometryException(id, "The replica cannot preserve the edge parameterization.");
        }
        catch (ArgumentException exception)
        {
            throw new StepGeometryException(id, "The moved edge support is degenerate.", exception);
        }
    }
}
