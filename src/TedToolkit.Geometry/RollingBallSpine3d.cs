namespace TedToolkit.Geometry;

/// <summary>A center and its two support contacts at a parameter of the source edge.</summary>
/// <param name="Center">The ball center.</param>
/// <param name="Derivative">The center velocity with respect to the source edge parameter.</param>
/// <param name="FirstParameters">The first contact in its support chart.</param>
/// <param name="FirstContact">The first contact in model space.</param>
/// <param name="SecondParameters">The second contact in its support chart.</param>
/// <param name="SecondContact">The second contact in model space.</param>
public readonly record struct RollingBallSpineSample(Point3d Center, Vector3d Derivative,
    Point2d FirstParameters, Point3d FirstContact, Point2d SecondParameters, Point3d SecondContact);

/// <summary>An evaluable rolling-ball centerline and its two contact rails.</summary>
/// <remarks>Each evaluation solves the offset intersection in the source edge's normal plane.
/// Stored stations supply initial guesses for the traced contact branch.</remarks>
public sealed partial class RollingBallSpine3d : ICurve3d
{
    private readonly BrepEdge _guide;
    private readonly RoundStationSupport _first;
    private readonly RoundStationSupport _second;
    private readonly SpineAnchor[] _anchors;
    private readonly double _tolerance;
    private readonly Brep.OpenRimStationClock? _openRim;

    internal RollingBallSpine3d(BrepEdgeId edge, BrepEdge guide, BrepFaceId firstFace, BrepFaceId secondFace,
        RoundStationSupport first, RoundStationSupport second, SpineAnchor[] anchors, double tolerance, bool isClosed,
        Brep.OpenRimStationClock? openRim)
    {
        Edge = edge;
        FirstFace = firstFace;
        SecondFace = secondFace;
        IsClosed = isClosed;
        _guide = guide;
        _first = first;
        _second = second;
        _anchors = anchors;
        _tolerance = tolerance;
        _openRim = openRim;
    }

    /// <summary>Gets the source edge ID within the snapshot that produced this spine.</summary>
    public BrepEdgeId Edge { get; }

    /// <summary>Gets the face providing the first support chart.</summary>
    public BrepFaceId FirstFace { get; }

    /// <summary>Gets the face providing the second support chart.</summary>
    public BrepFaceId SecondFace { get; }

    /// <summary>Gets whether the centerline and both contact rails close over the edge interval.</summary>
    public bool IsClosed { get; }

    internal (double First, double Second) SignedOffsets => (_first.Support.SignedOffset, _second.Support.SignedOffset);

    /// <inheritdoc />
    public double DomainStart => _guide.Interval.Min;

    /// <inheritdoc />
    public double DomainEnd => _guide.Interval.Max;

    /// <summary>Solves for the center, its first derivative, and both support contacts.</summary>
    /// <param name="parameter">The parameter on the source edge.</param>
    /// <param name="sample">The evaluated station when successful.</param>
    /// <param name="side">The one-sided limit at an interior joint.</param>
    /// <returns>True when the requested station is in range and its contact solve succeeds.</returns>
    public bool TryEvaluate(double parameter, out RollingBallSpineSample sample, SplineKnotSide side = SplineKnotSide.Right) =>
        TryEvaluateCore(parameter, side, includeAcceleration: false, out sample, out _);

    /// <inheritdoc />
    /// <exception cref="ArgumentOutOfRangeException">The parameter or knot side is outside its valid range.</exception>
    /// <exception cref="ArithmeticException">The contact solve fails at the requested station.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateEvaluation(parameter, side);
        return TryEvaluate(parameter, out var sample, side) ? sample.Center
            : throw new ArithmeticException("The rolling-ball spine could not be evaluated at this station.");
    }

    /// <inheritdoc />
    /// <exception cref="ArgumentOutOfRangeException">The parameter or knot side is outside its valid range.</exception>
    /// <exception cref="ArithmeticException">The contact solve fails or the guide does not supply the derivatives needed for the jet.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        ValidateEvaluation(parameter, side);
        if (!TryEvaluateCore(parameter, side, includeAcceleration: true, out var sample, out var acceleration))
            throw new ArithmeticException("The rolling-ball spine jet could not be evaluated at this station.");
        return new(sample.Center, sample.Derivative, acceleration);
    }

    private void ValidateEvaluation(double parameter, SplineKnotSide side)
    {
        if (!(parameter >= DomainStart && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
    }

    private bool TryEvaluateCore(double parameter, SplineKnotSide side, bool includeAcceleration,
        out RollingBallSpineSample sample, out Vector3d acceleration)
    {
        sample = default;
        acceleration = default;
        if (!(parameter >= DomainStart && parameter <= DomainEnd) || side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            return false;
        side = parameter == DomainStart ? SplineKnotSide.Right : parameter == DomainEnd ? SplineKnotSide.Left : side;
        var (firstSeed, secondSeed) = ReadSeeds(parameter);
        try
        {
            var jet = _guide.Curve.EvaluateJet(parameter, side);
            Point3d center = default, cap = default, wall = default;
            if (_openRim is { } clock &&
                !clock.TryRead(parameter, jet, 1, out firstSeed, out secondSeed, out center, out cap, out wall))
                return false;
            if (!ExactRoundBuilder.TrySolveSpineStation(
                _first with { Seed = firstSeed }, _second with { Seed = secondSeed },
                jet, _tolerance, includeAcceleration, out sample, out _, out _, out acceleration))
                return false;
            return _openRim is not { } rim || rim.Matches(sample, center, cap, wall, _tolerance);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private (Point2d First, Point2d Second) ReadSeeds(double parameter)
    {
        var lo = 0;
        var hi = _anchors.Length - 1;
        while (hi - lo > 1)
        {
            var middle = (lo + hi) / 2;
            if (_anchors[middle].Parameter <= parameter)
                lo = middle;
            else
                hi = middle;
        }
        var a = _anchors[lo];
        var b = _anchors[hi];
        var fraction = (parameter - a.Parameter) / (b.Parameter - a.Parameter);
        return (Interpolate(a.FirstSeed, b.FirstSeed, fraction), Interpolate(a.SecondSeed, b.SecondSeed, fraction));
    }

    private static Point2d Interpolate(Point2d a, Point2d b, double fraction) =>
        new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction));
}

internal readonly record struct SpineAnchor(double Parameter, RollingBallSpineSample Sample, Point2d FirstSeed,
    Point2d SecondSeed, Vector2d FirstRate, Vector2d SecondRate);
