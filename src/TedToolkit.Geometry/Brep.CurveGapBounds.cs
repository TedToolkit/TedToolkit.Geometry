namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds the maximum distance from a spatial spline to a face's surface rectangle.</summary>
    /// <param name="face">The face supplying the spline support and modeled rectangle.</param>
    /// <param name="curve">The Cartesian or homogeneous spatial B-spline.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="interval">A positive-length interval of the curve, or its active interval.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels point drops and interval subdivision.</param>
    /// <returns>True when the distance has a certified upper bound.</returns>
    /// <remarks>Trims and holes do not constrain the target. For a procedural face this bounds distance to its stored spline form.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face, resolution, or sufficient bound is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBoundCurveToFaceGap(BrepFaceId face, ICurve3d curve, out double upperBound,
        ParameterInterval? interval = null, double resolution = 1e-7, double? sufficientBound = null,
        CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        return CurveGapQueries.TryBoundSurfaceGapTo(curve, entity.Surface, entity.Plane, out upperBound,
            interval, entity.Surface.ActiveSurfaceBounds, resolution, sufficientBound, cancellationToken);
    }

    /// <summary>Bounds the two-way gap between a spatial edge and the image of one of its face trims.</summary>
    /// <param name="face">The face whose spline support lifts the trim.</param>
    /// <param name="loop">The loop containing the trim.</param>
    /// <param name="trimIndex">The zero-based trim index in the loop's natural direction.</param>
    /// <param name="upperBound">The certified Hausdorff bound in model units on success.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative upper bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels correspondence search and proof.</param>
    /// <returns>True when both directions are bounded for the modeled edge and trim intervals.</returns>
    /// <remarks>Spline edges and normalized segments are supported. UV parameters are lifted using the stored
    /// spline chart, with the edge and trim paired in their intrinsic directions.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, index, resolution or sufficient bound is invalid.</exception>
    /// <exception cref="ArgumentException">The loop does not belong to the face.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBoundEdgeTrimImageGap(BrepFaceId face, BrepLoopId loop, int trimIndex, out double upperBound,
        double resolution = 1e-7, double? sufficientBound = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var trim = GetLoopTrim(new(face, false), loop, trimIndex);
        upperBound = default;
        if (trim.Edge is not { } edgeId)
            return false;
        var edge = GetEdge(edgeId);
        var spline = edge.Curve switch
        {
            BSplineCurve curve => curve,
            LineSegment3d segment => segment.ToBSplineCurve(),
            _ => null,
        };
        var trimRange = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
        var parameters = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
        if (parameters is LineSegment3d line)
            parameters = line.ToBSplineCurve();
        return spline is not null && spline.TryBoundTrimImageGap(parameters, entity.Surface, out upperBound,
            edge.Interval, trimRange, entity.Surface.ActiveSurfaceBounds, resolution, sufficientBound, cancellationToken);
    }
}
