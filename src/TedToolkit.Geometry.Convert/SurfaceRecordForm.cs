namespace TedToolkit.Geometry.Convert;

/// <summary>An exact spline support for a rectangular window of a portable surface definition.</summary>
public sealed class SurfaceRecordForm
{
    private readonly SurfaceSplineForm? _angularForm;
    private readonly Vector2d _planeScale;
    private readonly double _profileOrigin;

    internal SurfaceRecordForm(BSplineSurface spline, Bounds2d recordDomain, Bounds2d splineDomain,
        Vector2d planeScale)
    {
        Spline = spline;
        RecordDomain = recordDomain;
        SplineDomain = splineDomain;
        _planeScale = planeScale;
    }

    internal SurfaceRecordForm(SurfaceSplineForm form, Bounds2d recordDomain, double profileOrigin = 0)
        : this(form.Spline, recordDomain, form.ModeledDomain, new(1, 1))
    {
        _angularForm = form;
        _profileOrigin = profileOrigin;
    }

    /// <summary>Gets the spline support. Its full knot domain can extend beyond the modeled window.</summary>
    public BSplineSurface Spline { get; }

    /// <summary>Gets the source window in the record's coordinates, using radians for angles.</summary>
    public Bounds2d RecordDomain { get; }

    /// <summary>Gets the modeled window in the spline's coordinates.</summary>
    public Bounds2d SplineDomain { get; }

    /// <summary>Maps a point of the source window to the corresponding spline coordinates.</summary>
    /// <param name="parameters">The coordinates in the record, including either endpoint of a full turn.</param>
    /// <returns>The coordinates at which the spline represents the same point.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameters are outside the source window.</exception>
    public Point2d ToSplineParameters(Point2d parameters)
    {
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y) || !RecordDomain.Contains(parameters))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        if (_angularForm is null)
            return new(parameters.X * _planeScale.X, parameters.Y * _planeScale.Y);

        var domain = _angularForm.AnalyticChart.Domain.V;
        return _angularForm.ToSplineParameters(new(parameters.X, Math.Clamp(parameters.Y - _profileOrigin, domain.Min, domain.Max)));
    }
}
