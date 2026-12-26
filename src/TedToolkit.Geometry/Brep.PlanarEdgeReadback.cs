using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The selected intrinsic edge intervals read in a planar coordinate frame.</summary>
/// <param name="Tolerance">The body-scale reading tolerance, or null when no edge vertices establish a scale.</param>
/// <param name="Pieces">One slot per selected edge, with null for an unreadable piece.</param>
public sealed record BrepPlanarEdges(double? Tolerance, ImmutableArray<PlanarCurvePiece?> Pieces);

public sealed partial class Brep
{
    /// <summary>Gets the model-space allowance used to read planar edges of this body.</summary>
    /// <param name="cancellationToken">Cancels the body scan.</param>
    /// <returns>Ten times the larger of 1e-9 and 1e-7 of the measured body size.</returns>
    /// <remarks>The size is the box diagonal of all vertices and three interior quarter samples of each
    /// intrinsic edge interval. Unevaluable samples are skipped. If this extent is zero or nonfinite,
    /// the vertex box supplies the size when possible, with a final fallback size of one.</remarks>
    /// <exception cref="OperationCanceledException">The body scan was canceled.</exception>
    public double GetPlanarEdgesTolerance(CancellationToken cancellationToken = default)
    {
        // SolidCraft kernel-solidcore/body.rs::span_of, Body::size and planar_edges_tolerance_at.
        cancellationToken.ThrowIfCancellationRequested();
        Point3d min = new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        Point3d max = new(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
        foreach (var vertex in Vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Include(vertex.Point);
        }
        var vertexSize = Math.Sqrt(max.OffsetFrom(min).LengthSquared);
        foreach (var edge in Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edge.Curve is not { } curve)
                continue;
            // ExactCurve::read accepts spline degrees 1 through 16, including an intersection's spline leader.
            var carrier = curve is SurfaceIntersectionCurve3d trace ? trace.Leader : curve;
            if (carrier is BSplineCurve { Degree: < 1 or > 16 } or HomogeneousBSplineCurve { Degree: < 1 or > 16 } ||
                curve is SurfaceIntersectionCurve3d { Leader: LineSegment3d })
                continue;
            for (var i = 1; i < 4; i++)
            {
                var parameter = edge.Interval.Min + (edge.Interval.Max - edge.Interval.Min) * i / 4.0;
                if (!double.IsFinite(parameter))
                    continue;
                try
                {
                    // The edge's interval uses the authored form's clock, even when it has an analytic label.
                    // Native ExactCurve uses the first derivative evaluation from the left span for a spline point.
                    var point = curve switch
                    {
                        BSplineCurve spline => spline.EvaluateWithDerivative(parameter, SplineKnotSide.Left).Point,
                        HomogeneousBSplineCurve spline => spline.EvaluateWithDerivative(parameter, SplineKnotSide.Left).Point,
                        Circle3d circle => circle.Evaluate(parameter),
                        Ellipse3d ellipse => ellipse.Evaluate(parameter),
                        _ => curve.Evaluate(parameter, SplineKnotSide.Left),
                    };
                    Include(point);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
                {
                    // This sample has no usable exact point.
                }
            }
        }
        var size = Math.Sqrt(max.OffsetFrom(min).LengthSquared);
        if (!(size > 0 && double.IsFinite(size)))
            size = vertexSize > 0 && double.IsFinite(vertexSize) ? vertexSize : 1;
        return Math.Max(size * 1e-7, 1e-9) * 10;

        void Include(Point3d point)
        {
            if (!point.IsFinite)
                return;
            min = new(Math.Min(min.X, point.X), Math.Min(min.Y, point.Y), Math.Min(min.Z, point.Z));
            max = new(Math.Max(max.X, point.X), Math.Max(max.Y, point.Y), Math.Max(max.Z, point.Z));
        }
    }

    /// <summary>Reads the selected spatial edges as exact planar curves, with analytic lines and circular arcs preferred.</summary>
    /// <param name="edges">Edge IDs in requested result order.</param>
    /// <param name="frame">The target coordinate frame.</param>
    /// <param name="cancellationToken">Cancels the edge scan.</param>
    /// <returns>The body-scale tolerance and one slot per ID, preserving intrinsic direction and repeated selections.</returns>
    /// <remarks>Edges on a nonparallel plane may produce an exact projected spline. Invalid IDs leave null slots.</remarks>
    /// <exception cref="ArgumentException">The target frame is invalid.</exception>
    /// <exception cref="OperationCanceledException">The edge scan was canceled.</exception>
    public BrepPlanarEdges ReadPlanarEdges(ReadOnlySpan<BrepEdgeId> edges, Frame3d frame, CancellationToken cancellationToken = default)
    {
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The target frame must be finite and orthonormal.", nameof(frame));
        cancellationToken.ThrowIfCancellationRequested();
        var pieces = new PlanarCurvePiece?[edges.Length];
        if (GetEdgeVertexBoxSize() is not { } size)
            return new(null, ImmutableArray.CreateRange(pieces));
        var tolerance = 10 * Math.Max(1e-9, size * 1e-7);
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = edges[i];
            if ((uint)id.Index >= (uint)Edges.Length)
                continue;
            var edge = GetEdge(id);
            if (GetPrismEndpoints(edge) is { } endpoints)
                pieces[i] = PlanarProfileEdgeReader.Project(edge, frame, Tolerance, reversed: false, parallelOnly: false,
                    endpoints, tolerance);
        }
        return new(tolerance, ImmutableArray.CreateRange(pieces));
    }
}
