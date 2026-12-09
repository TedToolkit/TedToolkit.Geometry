namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds the distance from a point to a witness on the modeled face support.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite query point in model coordinates.</param>
    /// <param name="parameterHint">The finite coordinates of the witness, clamped to the modeled UV rectangle.</param>
    /// <param name="upperBound">The outward distance bound in model units on success, or zero on failure.</param>
    /// <param name="cancellationToken">Cancels the query before evaluating the witness.</param>
    /// <returns>True when the witness and distance can be enclosed.</returns>
    /// <remarks>
    /// The supplied UV coordinates select the witness after clamping. They can select a point in a hole or
    /// outside a trimming loop. The modeled spline uses the higher-parameter span at an interior knot and
    /// the in-domain span at a domain end. A retained sweep includes its certified form deviation. An
    /// unsupported exact support or unrepresentable finite bound returns <see langword="false"/>.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBoundPointToFaceGap(BrepFaceId face, Point3d point, Point2d parameterHint, out double upperBound,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        upperBound = 0;
        if (!point.IsFinite || !parameterHint.IsFinite)
            return false;
        var entity = RequireFaceForQuery(face);
        if (entity.ProceduralBlend is not null)
            return false;

        // SolidCore point_face_gap_bound uses the modeled rectangle and an explicit point on its support.
        var domain = entity.ModeledDomain ?? entity.Surface.ActiveSurfaceBounds;
        var uv = domain.Clamp(parameterHint);
        RoundedVector3d witness;
        if (entity.Plane is { } plane)
        {
            if (!plane.TryGetPointBounds(uv, out var box))
                return false;
            witness = new(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y), new(box.Min.Z, box.Max.Z));
        }
        else
        {
            // The clamped boundary belongs to the extracted modeled patch. The order-zero jet
            // uses the same knot side as ordinary modeled spline evaluation.
            if (!SurfaceCertification.TryReadGapSurfaceJet(entity.Surface, uv.X, uv.Y, 0, out var site))
                return false;
            witness = site.Position;
        }

        var delta = witness - new RoundedVector3d(point);
        var bound = delta.ScaledLength().TightAdd(entity.ProceduralSweep?.FormDeviationBound ?? 0).High;
        if (!double.IsFinite(bound))
            return false;
        upperBound = bound;
        return true;
    }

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
