namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Gets the outward face uses of an edge incident to exactly two distinct faces.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <returns>The uses in face index order, or null when the edge has a different number of distinct incident faces.</returns>
    /// <exception cref="NotSupportedException">Either face has material on both sides or no complete pair of face uses.</exception>
    public (BrepFaceUse First, BrepFaceUse Second)? GetOutwardSeamFaceUses(BrepEdgeId edge)
    {
        if (ReadTwoSeamFaces(edge) is not { } pair)
            return null;
        return (ReadOutwardFaceUse(pair.First), ReadOutwardFaceUse(pair.Second));
    }

    /// <summary>Gets the outward face use and trim direction of an edge used exactly once.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <returns>The face use and whether its trim runs along increasing curve parameters, or null for a non-boundary edge.</returns>
    /// <exception cref="NotSupportedException">The face has material on both sides or no complete pair of face uses.</exception>
    public (BrepFaceUse FaceUse, bool RunsForward)? GetOutwardBoundaryFaceUse(BrepEdgeId edge)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 1)
            return null;
        var trim = uses[0];
        var use = ReadOutwardFaceUse(trim.Face);
        return (use, trim.IsUpper == use.IsReversed);
    }

    /// <summary>Gets the largest sampled acute angle across an edge between two distinct faces.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <returns>The maximum angle in radians, or null when too few stations have a regular measurement.</returns>
    /// <exception cref="ArgumentException">The edge has a different number of distinct incident faces.</exception>
    public double? GetEdgeSeamNormalAngle(BrepEdgeId edge)
    {
        var entity = RequireEdgeForQuery(edge);
        var pair = ReadTwoSeamFaces(edge) ?? throw new ArgumentException("The edge must join two distinct faces.", nameof(edge));
        var first = GetFace(pair.First);
        var second = GetFace(pair.Second);
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length == 2 && ReadTrimmedNormalAngle(entity, uses[0], uses[1]) is { } measured)
            return measured;
        return SeamContinuityQueries.GetMaximumNormalAngle(entity.Curve, entity.Interval,
            (first, first.FirstSideIsReversed), (second, second.FirstSideIsReversed));
    }

    private double? ReadTrimmedNormalAngle(BrepEdge edge, BrepEdgeUseReference a, BrepEdgeUseReference b)
    {
        var first = GetFace(a.Face);
        var second = GetFace(b.Face);
        var firstTrim = GetLoop(first.Loops[a.LoopIndex]).GetTrim(a.TrimIndex).ParameterCurve;
        var secondTrim = GetLoop(second.Loops[b.LoopIndex]).GetTrim(b.TrimIndex).ParameterCurve;
        var tolerance = Math.Max(Tolerance, edge.Tolerance);
        var maximum = 0d;
        foreach (var (start, end, count) in SeamContinuityQueries.NormalAngleSamplingParts)
        {
            for (var i = 0; i < count; i++)
            {
                var parameter = edge.Interval.Evaluate(double.Lerp(start, end, i / (count - 1d)));
                var point = edge.Curve.Evaluate(parameter, parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!ReadNormal(first, firstTrim, parameter, point, out var normalA) ||
                    !ReadNormal(second, secondTrim, parameter, point, out var normalB))
                    return null;
                var angle = Math.Atan2(normalA.Cross(normalB).Length, Math.Abs(normalA.Dot(normalB)));
                maximum = Math.Max(maximum, angle);
            }
        }
        return double.IsFinite(maximum) ? maximum : null;

        bool ReadNormal(BrepFace face, ICurve3d trim, double parameter, Point3d point, out Vector3d normal)
        {
            normal = default;
            if (!TryReadEdgeUseFaceFrame(face, face.FirstSideIsReversed, trim, edge, parameter, out var frame))
                return false;
            var uv = frame.SurfaceParameters;
            var lifted = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
            if (point.OffsetFrom(lifted).Length > tolerance)
                return false;
            normal = frame.Normal.Direction;
            return true;
        }
    }

    /// <summary>Encloses the largest acute normal angle along an edge shared by two distinct faces.</summary>
    /// <param name="edge">The seam edge in this snapshot.</param>
    /// <param name="limitRadians">An angle used to guide subdivision, in radians.</param>
    /// <param name="cancellationToken">Cancels projection or subdivision.</param>
    /// <returns>The enclosure, or null when the spline supports and seam do not yield a proof.</returns>
    /// <exception cref="ArgumentException">The edge has a different number of distinct incident faces.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge, its interval, or the angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public SeamNormalAngleEnclosure? GetEdgeSeamNormalAngleEnclosure(BrepEdgeId edge, double limitRadians = 0,
        CancellationToken cancellationToken = default)
    {
        var entity = RequireEdgeForQuery(edge);
        var pair = ReadTwoSeamFaces(edge) ?? throw new ArgumentException("The edge must join two distinct faces.", nameof(edge));
        if (!(limitRadians >= 0 && double.IsFinite(limitRadians)))
            throw new ArgumentOutOfRangeException(nameof(limitRadians));
        cancellationToken.ThrowIfCancellationRequested();
        var first = GetFace(pair.First);
        var second = GetFace(pair.Second);
        if (first.ProceduralBlend is not null || second.ProceduralBlend is not null)
            return null;
        if (!(entity.Interval.Length > 0 && double.IsFinite(entity.Interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(edge), "The edge interval must be finite and have positive length.");
        var spline = entity.Curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d
            ? BrepCurveGeometry.ToBoundedSpline(entity, Tolerance)
            : BrepCurveGeometry.ReadExactAffineSpline(entity.Curve, entity.Interval);
        return spline is null ? null : SeamContinuityQueries.GetNormalAngleEnclosure(spline, new(spline.DomainStart, spline.DomainEnd),
            first.Surface, second.Surface, limitRadians, cancellationToken);
    }

    /// <summary>Measures G0 through G4 across two supplied face uses at an edge parameter.</summary>
    /// <param name="edge">The guiding edge in this snapshot.</param>
    /// <param name="parameter">A finite parameter on the edge's support.</param>
    /// <param name="first">The first face use in this snapshot.</param>
    /// <param name="second">The second face use in this snapshot.</param>
    /// <returns>The measured differences, or null when the station cannot be resolved.</returns>
    public SeamContinuityMeasure? MeasureEdgeContinuity(BrepEdgeId edge, double parameter, BrepFaceUse first, BrepFaceUse second) =>
        SeamContinuityQueries.Measure(RequireEdgeForQuery(edge).Curve, parameter,
            (RequireFaceForQuery(first.Face), first.IsReversed), (RequireFaceForQuery(second.Face), second.IsReversed));

    /// <summary>Measures G0 through G4 at evenly spaced parameters of a modeled edge interval.</summary>
    /// <param name="edge">The guiding edge in this snapshot.</param>
    /// <param name="first">The first face use in this snapshot.</param>
    /// <param name="second">The second face use in this snapshot.</param>
    /// <param name="stationCount">The requested number of stations before unresolved stations are omitted.</param>
    /// <returns>The resolved stations and their measurements in edge order.</returns>
    public SeamContinuityStation[] SampleEdgeContinuity(BrepEdgeId edge, BrepFaceUse first, BrepFaceUse second, int stationCount)
    {
        var entity = RequireEdgeForQuery(edge);
        return SeamContinuityQueries.Sample(entity.Curve, entity.Interval, (RequireFaceForQuery(first.Face), first.IsReversed),
            (RequireFaceForQuery(second.Face), second.IsReversed), stationCount);
    }

    private BrepFaceUse ReadOutwardFaceUse(BrepFaceId face)
    {
        var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        if (sides[face.Index] is not { } isReversed)
            throw new NotSupportedException("Each seam face must have a resolvable outward use.");
        return new(face, isReversed);
    }

    private (BrepFaceId First, BrepFaceId Second)? ReadTwoSeamFaces(BrepEdgeId edge)
    {
        BrepFaceId? first = null, second = null;
        foreach (var use in GetRadialEdgeUses(edge))
        {
            if (use.Face == first || use.Face == second)
                continue;
            if (!first.HasValue)
                first = use.Face;
            else if (!second.HasValue)
                second = use.Face;
            else
                return null;
        }
        if (first is not { } a || second is not { } b)
            return null;
        return a.Index < b.Index ? (a, b) : (b, a);
    }
}
